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
 *   ATtiny1604 (14-SOIC) : PA1 = USART0 TxD (pin 11), PA7 = LUT1-OUT (pin 5)
 *                          (alt TxD: PB2 via PORTMUX_USART0_ALT1_gc)
 *
 * Notes:
 *   - TCA0 WO0 generates 500 kHz (PER=19, CMP0=10 @ 10 MHz) -> CCL LUT1 IN0
 *   - CCL TRUTH1 = 0x02 (~TxD && TCA0) -> idle (TxD=1) outputs 0V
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
#include <stdint.h>
#include <stddef.h>

/* 1200 bps @ 10 MHz (USARTn.BAUD = 64 * F_CPU / (16 * baud) = 4 * F_CPU / baud) */
#define UART_BAUD_VALUE(baud) ((uint16_t)(((uint32_t)F_CPU * 4UL) / (uint32_t)(baud)))

/* CRC-16/IBM (Modbus, poly 0xA001 reflected, init 0xFFFF) */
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
    /* Prescaler = 2 (20 MHz OSC20M -> 10 MHz) */
    ccp_write_io((volatile uint8_t *)&CLKCTRL.MCLKCTRLB,
                 CLKCTRL_PDIV_2X_gc | CLKCTRL_PEN_bm);
}

static void tca0_init_500khz(void) {
    /* 10 MHz / (19 + 1) = 500 kHz, CMP0 = 10 -> ~50% duty */
    TCA0.SINGLE.CTRLB = TCA_SINGLE_WGMODE_SINGLESLOPE_gc | TCA_SINGLE_CMP0EN_bm;
    TCA0.SINGLE.PER   = 19;
    TCA0.SINGLE.CMP0  = 10;
    TCA0.SINGLE.CTRLA = TCA_SINGLE_CLKSEL_DIV1_gc | TCA_SINGLE_ENABLE_bm;
}

static void usart0_init_1200bps(void) {
#if defined(__AVR_ATtiny1604__)
    /* Default TxD on ATtiny1604 is PA1 (alt: PB2 via PORTMUX_USART0_ALT1_gc) */
    PORTA.DIRSET = PIN1_bm;
#elif defined(__AVR_ATtiny402__)
    /* Default TxD on ATtiny402 is PA6 */
    PORTA.DIRSET = PIN6_bm;
#else
#error "Unsupported MCU for USART0 TxD pin mapping"
#endif

    USART0.BAUD  = UART_BAUD_VALUE(1200U);
    USART0.CTRLC = USART_CHSIZE_8BIT_gc | USART_PMODE_DISABLED_gc | USART_SBMODE_1BIT_gc;
    USART0.CTRLB = USART_TXEN_bm;
}

static void ccl_lut1_init_ook_pa7(void) {
    /* PA7 = LUT1-OUT on both ATtiny402 and ATtiny1604 */
    PORTA.DIRSET = PIN7_bm;

    /* Disable before configuring protected LUT registers */
    CCL.CTRLA = 0;
    CCL.LUT1CTRLA = 0;

    /* IN0 = TCA0 (WO0), IN1 = USART0 (TxD) */
    CCL.LUT1CTRLB = CCL_INSEL0_TCA0_gc | CCL_INSEL1_USART0_gc;
    /* IN2 = MASK (0) */
    CCL.LUT1CTRLC = CCL_INSEL2_MASK_gc;

    /* Truth table: output 1 when IN1(TxD)==0 and IN0(TCA0)==1 (0x02) */
    CCL.TRUTH1 = 0x02;

    /* Combinational output (FILTSEL=DISABLE), OUTEN=1 on PA7, ENABLE=1 */
    CCL.LUT1CTRLA = CCL_FILTSEL_DISABLE_gc | CCL_OUTEN_bm | CCL_ENABLE_bm;
    CCL.CTRLA     = CCL_ENABLE_bm;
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

    /* Preamble (0x55) */
    uart_putc(preamble);

    /* 10-byte payload + CRC-16 calculation */
    for (size_t i = 0; i < 10; i++) {
        uint8_t v = payload[i];
        crc = crc16_update(crc, v);
        uart_putc(v);
    }

    /* Append CRC-16 (little-endian) */
    uart_putc((uint8_t)(crc & 0xFFU));
    uart_putc((uint8_t)((crc >> 8) & 0xFFU));

    uart_flush();
}

int main(void) {
    clk_init_10mhz();
    tca0_init_500khz();
    usart0_init_1200bps();
    ccl_lut1_init_ook_pa7();

    const uint8_t payload[10] = {
        0x01, 0x02, 0x03, 0x04, 0x05,
        0x06, 0x07, 0x08, 0x09, 0x0A
    };

    while (1) {
        send_ook_frame(payload);

        /* ~1s idle gap for bench check (replace with RTC/sleep in production) */
        for (volatile uint32_t d = 0; d < 400000UL; d++) {
            ;
        }
    }
}
