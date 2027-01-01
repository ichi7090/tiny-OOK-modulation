/*
 * Pin Assignment (500 kHz carrier-gated OOK TX, 10 MHz CLK_PER)
 *
 * Common / Bus:
 *   PA0       : UPDI / RESET (programming, do not load)
 *   PA7       : LUT1-OUT -> R2 (330R) -> C1 (0.01uF) -> 2-wire OOK bus
 *   PA3       : Unused (no CCL LUT1-OUT on 402/1604; keep high-Z or fixed)
 *
 * MCU-specific USART0 TxD (routed internally to CCL LUT1 IN1):
 *   ATtiny402 (8-SOIC)  : PA6 = USART0 TxD (pin 2), PA7 = LUT1-OUT (pin 3)
 *                        TWI0 default: PA1=SDA, PA2=SCL
 *   ATtiny1604 (14-SOIC) : PA1 = USART0 TxD (pin 11), PA7 = LUT1-OUT (pin 5)
 *                        (alt TxD: PB2 via PORTMUX_USART0_ALT1_gc)
 *                        TWI0 default: PB1=SDA, PB0=SCL
 *
 * Payload Layout (10 bytes + 0x55 preamble + 2-byte Modbus CRC-16 = 13 bytes):
 *   [0..1] : TMP117 raw temperature (int16 BE, 7.8125 mdegC/LSB)
 *   [2..3] : TMP117 config/status register (uint16 BE)
 *   [4..5] : Frame sequence counter (uint16 BE)
 *   [6]    : Sensor OK flags (bit0: TMP117, bit1: LPS33K)
 *   [7..9] : LPS33K raw pressure (uint24 BE: OUT_H, OUT_L, OUT_XL; /4096 = hPa)
 */
/*
 * OOK Modulation Logic (inverted UART TX gating):
 *   OUT = (~TxD) && CLK_500k  (CCL LUT1: IN2=MASK(0), IN1=USART0 TxD, IN0=TCA0 WO0)
 *   TRUTH1 = 0x02 -> outputs 500 kHz burst only during Start/Data 0 (TxD=0);
 *                    idle/Mark (TxD=1) is 0V (stops carrier, saves power/EMI).
 *
 * Receiver / Demodulation note:
 *   - Frame bits are inverted relative to standard UART (start = VDET rising edge).
 *   - Preamble 0x55 inverts to 0xAA (still usable for bit/frame sync).
 *   - Invert received payload/CRC bytes before CRC-16 verification.
 */

#define F_CPU 10000000UL

#include <avr/io.h>
#include <avr/cpufunc.h>
#include <avr/interrupt.h>
#include <avr/sleep.h>
#include <stdint.h>
#include <stddef.h>

/* Telemetry / Burst tuning */
#define TX_INTERVAL_SEC   60U
#define TX_BURST_COUNT    2U
#define TX_BURST_GAP_MS   30U

/* TMP117 I2C constants */
#define TMP117_ADDR_7BIT         0x48U  /* ADD0=GND */
#define TMP117_REG_TEMP          0x00U
#define TMP117_REG_CONF          0x01U
#define TMP117_CFG_ONESHOT_AVG64 0x0360U
#define TMP117_DATA_READY_bm     (1U << 13)

/* LPS33K I2C constants */
#define LPS33K_ADDR_7BIT         0x5DU  /* SA0=VDD (0x5C if SA0=GND) */
#define LPS33K_REG_CTRL1         0x10U
#define LPS33K_REG_CTRL2         0x11U
#define LPS33K_REG_STATUS        0x27U
#define LPS33K_REG_PRESS_XL      0x28U
#define LPS33K_CTRL1_PD_BDU      0x02U  /* ODR=000 (Power-down/One-Shot), BDU=1 */
#define LPS33K_CTRL2_ONESHOT     0x11U  /* IF_ADD_INC=1, ONE_SHOT=1 */
#define LPS33K_STATUS_PDA_bm     0x01U

/* TWI0 baud @ 10 MHz (~100 kHz standard mode) */
#define TWI0_BAUD_100KHZ 45U

/* 1200 bps @ 10 MHz */
#define UART_BAUD_VALUE(baud) ((uint16_t)(((uint32_t)F_CPU * 4UL) / (uint32_t)(baud)))

static volatile uint16_t g_sec_ticks = 0;

ISR(RTC_PIT_vect) {
    RTC.PITINTFLAGS = RTC_PI_bm;
    g_sec_ticks++;
}

static uint16_t crc16_update(uint16_t crc, uint8_t data) {
    crc ^= data;
    for (uint8_t i = 0; i < 8; i++) {
        if (crc & 0x0001U) {
            crc = (crc >> 1) ^ 0xA001U;
        } else {
            crc >>= 1;
        }
    }
    return crc;
}

static void clk_init_10mhz(void) {
    ccp_write_io((volatile uint8_t *)&CLKCTRL.MCLKCTRLB,
                 CLKCTRL_PDIV_2X_gc | CLKCTRL_PEN_bm);
}

static void rtc_pit_init_1hz(void) {
    while (RTC.PITSTATUS & RTC_CTRLBUSY_bm) {
        ;
    }
    RTC.CLKSEL = RTC_CLKSEL_INT32K_gc;
    RTC.PITINTCTRL = RTC_PI_bm;
    RTC.PITCTRLA = RTC_PERIOD_CYC32768_gc | RTC_PITEN_bm;
}

static void delay_ms_busy(uint16_t ms) {
    while (ms--) {
        for (volatile uint16_t i = 0; i < 1250U; i++) {
            ;
        }
    }
}

static void tca0_enable_500khz(void) {
    TCA0.SINGLE.CTRLB = TCA_SINGLE_WGMODE_SINGLESLOPE_gc | TCA_SINGLE_CMP0EN_bm;
    TCA0.SINGLE.PER   = 19;
    TCA0.SINGLE.CMP0  = 10;
    TCA0.SINGLE.CTRLA = TCA_SINGLE_CLKSEL_DIV1_gc | TCA_SINGLE_ENABLE_bm;
}

static void tca0_disable(void) {
    TCA0.SINGLE.CTRLA = 0;
}

static void usart0_enable_1200bps(void) {
#if defined(__AVR_ATtiny1604__)
    PORTA.DIRSET = PIN1_bm;
#elif defined(__AVR_ATtiny402__)
    PORTA.DIRSET = PIN6_bm;
#else
#error "Unsupported MCU for USART0 TxD pin mapping"
#endif

    USART0.BAUD  = UART_BAUD_VALUE(1200U);
    USART0.CTRLC = USART_CHSIZE_8BIT_gc | USART_PMODE_DISABLED_gc | USART_SBMODE_1BIT_gc;
    USART0.CTRLB = USART_TXEN_bm;
}

static void usart0_disable(void) {
    USART0.CTRLB = 0;
}

static void ccl_lut1_enable_ook_pa7(void) {
    PORTA.DIRSET = PIN7_bm;

    CCL.CTRLA = 0;
    CCL.LUT1CTRLA = 0;

    CCL.LUT1CTRLB = CCL_INSEL0_TCA0_gc | CCL_INSEL1_USART0_gc;
    CCL.LUT1CTRLC = CCL_INSEL2_MASK_gc;
    CCL.TRUTH1    = 0x02;

    CCL.LUT1CTRLA = CCL_FILTSEL_DISABLE_gc | CCL_OUTEN_bm | CCL_ENABLE_bm;
    CCL.CTRLA     = CCL_ENABLE_bm;
}

static void ccl_disable(void) {
    CCL.LUT1CTRLA = 0;
    CCL.CTRLA = 0;
    PORTA.OUTCLR = PIN7_bm;
}

static void twi0_enable(void) {
    TWI0.MBAUD   = TWI0_BAUD_100KHZ;
    TWI0.MCTRLA  = TWI_ENABLE_bm;
    TWI0.MSTATUS = TWI_BUSSTATE_IDLE_gc;
}

static void twi0_disable(void) {
    TWI0.MCTRLA = 0;
}

static uint8_t twi0_wait_w(uint16_t timeout) {
    while (!(TWI0.MSTATUS & TWI_WIF_bm)) {
        if (TWI0.MSTATUS & (TWI_ARBLOST_bm | TWI_BUSERR_bm)) {
            return 0;
        }
        if (--timeout == 0) {
            return 0;
        }
    }
    return (TWI0.MSTATUS & TWI_RXACK_bm) ? 0 : 1;
}

static uint8_t twi0_wait_r(uint16_t timeout) {
    while (!(TWI0.MSTATUS & TWI_RIF_bm)) {
        if (TWI0.MSTATUS & (TWI_ARBLOST_bm | TWI_BUSERR_bm)) {
            return 0;
        }
        if (--timeout == 0) {
            return 0;
        }
    }
    return 1;
}

static uint8_t i2c_write_bytes(uint8_t addr7, uint8_t reg, const uint8_t *buf, uint8_t len) {
    TWI0.MADDR = (uint8_t)(addr7 << 1);
    if (!twi0_wait_w(4000U)) {
        TWI0.MCTRLB = TWI_MCMD_STOP_gc;
        return 0;
    }

    TWI0.MDATA = reg;
    if (!twi0_wait_w(4000U)) {
        TWI0.MCTRLB = TWI_MCMD_STOP_gc;
        return 0;
    }

    for (uint8_t i = 0; i < len; i++) {
        TWI0.MDATA = buf[i];
        if (!twi0_wait_w(4000U)) {
            TWI0.MCTRLB = TWI_MCMD_STOP_gc;
            return 0;
        }
    }

    TWI0.MCTRLB = TWI_MCMD_STOP_gc;
    return 1;
}

static uint8_t i2c_read_bytes(uint8_t addr7, uint8_t reg, uint8_t *buf, uint8_t len) {
    TWI0.MADDR = (uint8_t)(addr7 << 1);
    if (!twi0_wait_w(4000U)) {
        TWI0.MCTRLB = TWI_MCMD_STOP_gc;
        return 0;
    }

    TWI0.MDATA = reg;
    if (!twi0_wait_w(4000U)) {
        TWI0.MCTRLB = TWI_MCMD_STOP_gc;
        return 0;
    }

    TWI0.MADDR = (uint8_t)((addr7 << 1) | 0x01U);
    for (uint8_t i = 0; i < len; i++) {
        if (!twi0_wait_r(4000U)) {
            TWI0.MCTRLB = TWI_MCMD_STOP_gc;
            return 0;
        }
        buf[i] = TWI0.MDATA;
        if ((i + 1U) < len) {
            TWI0.MCTRLB = TWI_ACKACT_ACK_gc | TWI_MCMD_RECVTRANS_gc;
        } else {
            TWI0.MCTRLB = TWI_ACKACT_NACK_gc | TWI_MCMD_STOP_gc;
        }
    }
    return 1;
}

static uint8_t tmp117_write_reg16(uint8_t reg, uint16_t val) {
    uint8_t d[2] = {(uint8_t)(val >> 8), (uint8_t)(val & 0xFFU)};
    return i2c_write_bytes(TMP117_ADDR_7BIT, reg, d, 2);
}

static uint8_t tmp117_read_reg16(uint8_t reg, uint16_t *out) {
    uint8_t d[2];
    if (!i2c_read_bytes(TMP117_ADDR_7BIT, reg, d, 2)) {
        return 0;
    }
    *out = ((uint16_t)d[0] << 8) | d[1];
    return 1;
}

static uint8_t tmp117_read_oneshot_avg64(int16_t *raw_temp, uint16_t *status_out) {
    uint16_t cfg = 0;

    if (!tmp117_write_reg16(TMP117_REG_CONF, TMP117_CFG_ONESHOT_AVG64)) {
        return 0;
    }

    for (uint16_t t = 0; t < 1500U; t++) {
        delay_ms_busy(1U);
        if (tmp117_read_reg16(TMP117_REG_CONF, &cfg) && (cfg & TMP117_DATA_READY_bm)) {
            break;
        }
    }

    if (!(cfg & TMP117_DATA_READY_bm)) {
        return 0;
    }

    uint16_t raw = 0;
    if (!tmp117_read_reg16(TMP117_REG_TEMP, &raw)) {
        return 0;
    }

    *raw_temp = (int16_t)raw;
    *status_out = cfg;
    return 1;
}

static uint8_t lps33k_read_oneshot(uint8_t press_be[3]) {
    uint8_t v = LPS33K_CTRL1_PD_BDU;
    if (!i2c_write_bytes(LPS33K_ADDR_7BIT, LPS33K_REG_CTRL1, &v, 1)) {
        return 0;
    }

    v = LPS33K_CTRL2_ONESHOT;
    if (!i2c_write_bytes(LPS33K_ADDR_7BIT, LPS33K_REG_CTRL2, &v, 1)) {
        return 0;
    }

    uint8_t st = 0;
    for (uint8_t t = 0; t < 100U; t++) {
        delay_ms_busy(1U);
        if (i2c_read_bytes(LPS33K_ADDR_7BIT, LPS33K_REG_STATUS, &st, 1) && (st & LPS33K_STATUS_PDA_bm)) {
            break;
        }
    }

    if (!(st & LPS33K_STATUS_PDA_bm)) {
        return 0;
    }

    /* Read OUT_XL (0x28), OUT_L (0x29), OUT_H (0x2A) via auto-increment */
    uint8_t raw[3];
    if (!i2c_read_bytes(LPS33K_ADDR_7BIT, LPS33K_REG_PRESS_XL, raw, 3)) {
        return 0;
    }

    /* Pack as big-endian uint24 (OUT_H, OUT_L, OUT_XL) */
    press_be[0] = raw[2];
    press_be[1] = raw[1];
    press_be[2] = raw[0];
    return 1;
}

static void uart_putc(uint8_t b) {
    while (!(USART0.STATUS & USART_DREIF_bm)) {
        ;
    }
    USART0.TXDATAL = b;
}

static void uart_flush(void) {
    while (!(USART0.STATUS & USART_TXCIF_bm)) {
        ;
    }
    USART0.STATUS = USART_TXCIF_bm;
}

static void send_ook_frame(const uint8_t payload[10]) {
    const uint8_t preamble = 0x55;
    uint16_t crc = 0xFFFFU;

    uart_putc(preamble);

    for (size_t i = 0; i < 10; i++) {
        uint8_t v = payload[i];
        crc = crc16_update(crc, v);
        uart_putc(v);
    }

    uart_putc((uint8_t)(crc & 0xFFU));
    uart_putc((uint8_t)((crc >> 8) & 0xFFU));
    uart_flush();
}

static void sleep_pwr_down(void) {
    set_sleep_mode(SLEEP_MODE_PWR_DOWN);
    sleep_enable();
    sei();
    sleep_cpu();
    sleep_disable();
}

int main(void) {
    uint16_t seq = 0;

    clk_init_10mhz();
    rtc_pit_init_1hz();
    sei();

    while (1) {
        uint8_t payload[10] = {0};
        int16_t temp_raw = 0;
        uint16_t cfg_status = 0;
        uint8_t press_be[3] = {0};
        uint8_t flags = 0;

        /* 1. Read TMP117 and LPS33K over TWI0 */
        twi0_enable();
        if (tmp117_read_oneshot_avg64(&temp_raw, &cfg_status)) {
            flags |= 0x01U;
        }
        if (lps33k_read_oneshot(press_be)) {
            flags |= 0x02U;
        }
        twi0_disable();

        /* 2. Build 10-byte payload */
        payload[0] = (uint8_t)((uint16_t)temp_raw >> 8);
        payload[1] = (uint8_t)((uint16_t)temp_raw & 0xFFU);
        payload[2] = (uint8_t)(cfg_status >> 8);
        payload[3] = (uint8_t)(cfg_status & 0xFFU);
        payload[4] = (uint8_t)(seq >> 8);
        payload[5] = (uint8_t)(seq & 0xFFU);
        payload[6] = flags;
        payload[7] = press_be[0];
        payload[8] = press_be[1];
        payload[9] = press_be[2];
        seq++;

        /* 3. Transmit OOK bursts */
        tca0_enable_500khz();
        usart0_enable_1200bps();
        ccl_lut1_enable_ook_pa7();

        for (uint8_t b = 0; b < TX_BURST_COUNT; b++) {
            send_ook_frame(payload);
            if ((b + 1U) < TX_BURST_COUNT) {
                delay_ms_busy(TX_BURST_GAP_MS);
            }
        }

        ccl_disable();
        usart0_disable();
        tca0_disable();

        /* 4. Sleep until next 60s tick */
        while (g_sec_ticks < TX_INTERVAL_SEC) {
            sleep_pwr_down();
        }
        cli();
        g_sec_ticks -= TX_INTERVAL_SEC;
        sei();
    }
}
