/*
 * This is free and unencumbered software released into the public domain.
 * See the LICENSE file for additional details.
 *
 * Designed by Chris Hooper in 2026.
 *
 * ---------------------------------------------------------------------
 *
 * Amiga RTC interface handling.
 */

#include <stdint.h>

#include <libopencm3/stm32/timer.h>
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/cm3/nvic.h>

#include <libopencm3/stm32/f2/rtc.h>
#include <libopencm3/stm32/f2/rcc.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/syscfg.h>
#include <libopencm3/stm32/exti.h>
#include <libopencm3/cm3/nvic.h>
#include <libopencm3/cm3/scb.h>

#include <string.h>
#include "main.h"
#include "amigartc.h"
#include "bec_cmd.h"
#include "crc32.h"
#include "config.h"
#include "gpio.h"
#include "uart.h"
#include "utils.h"
#include "rtc.h"
#include "timer.h"
#include "cmdline.h"
#include "msg.h"
#include "utils.h"
#include "version.h"

#define RP_MAGIC_HI 0
#define RP_MAGIC_LO 1

/* Enable capture of RP5C01 accesses in interrupt handler */
#define INTERRUPT_CAPTURE_RP5C01

#define likely(x)   __builtin_expect((x), 1)
#define unlikely(x) __builtin_expect((x), 0)

#define RAM_FUNCTION __attribute__((section(".ramtext")))

#ifdef INTERRUPT_CAPTURE_RP5C01
static uint16_t amigartc_cap[256];
static uint16_t amigartc_tick[256];
static uint8_t  amigartc_prod;
#endif

volatile uint8_t rtc_data[4][0x10];
volatile uint8_t rtc_cur_bank;
static volatile uint8_t rtc_timer_en;
static volatile uint8_t rtc_touched;
static volatile uint8_t rtc_ram_touched;

/*
 * RP5C01 TEST and RESET registers always read as 0, regardless of
 * what was written there.
 */
static const uint8_t rtc_mask[4][0x10] = {
    { 0xf, 0x7, 0xf, 0x7, 0xf, 0x3, 0x7, 0xf,
      0x3, 0xf, 0x1, 0xf, 0xf, 0xf, 0x0, 0x0 },
    { 0x0, 0x0, 0xf, 0x7, 0xf, 0x3, 0x7, 0xf,
      0x3, 0x0, 0x1, 0x3, 0x0, 0xf, 0x0, 0x0 },
    { 0xf, 0xf, 0xf, 0xf, 0xf, 0xf, 0xf, 0xf,
      0xf, 0xf, 0xf, 0xf, 0xf, 0xf, 0x0, 0x0 },
    { 0xf, 0xf, 0xf, 0xf, 0xf, 0xf, 0xf, 0xf,
      0xf, 0xf, 0xf, 0xf, 0xf, 0xf, 0x0, 0x0 },
};

static const uint8_t bec_magic[] = { 0xc, 0xd, 0x6, 0x8 };

uint8_t         bec_msg_inbuf[BEC_MSG_BUF_SIZE];
uint8_t         bec_msg_outbuf[BEC_MSG_BUF_SIZE];
volatile uint   bec_msg_out_max;    // Message length in nibbles
volatile uint   bec_msg_out;        // Current send position in nibbles
volatile uint   bec_msg_in;         // Current receive position in nibbles
static volatile uint8_t bec_msg_fast_pending;  // Message for exti1_isr()
static uint64_t bec_msg_in_timeout;
uint64_t        bec_msg_out_timeout;
char            bec_errormsg_delayed[80];  // Error message for slow path


/*
 * RP5C01 registers (each register is 4 bits)
 *
 *      MODE0              MODE1                MODE2   MODE3   Amiga Addr
 *   0  1-second counter   x (0)                RAM     RAM     dc0001
 *   1  10-second counter  x (0)                RAM     RAM     dc0005
 *   2  1-minute counter   1-minute alarm       RAM     RAM     dc0009
 *   3  10-minute counter  10-minute alarm      RAM     RAM     dc000d
 *   4  1-hour counter     1-hour alarm         RAM     RAM     dc0011
 *   5  10-hour counter    10-hour alarm        RAM     RAM     dc0015
 *   6  day-of-week count  day-of-week alarm    RAM     RAM     dc0019
 *   7  1-day counter      1-day alarm          RAM     RAM     dc001d
 *   8  10-day counter     10-day alarm         RAM     RAM     dc0021
 *   9  1-month counter    x (0)                RAM     RAM     dc0025
 *   A  10-month counter   12/24 hour+AM/PM     RAM     RAM     dc0029
 *   B  1-year counter     Leap year counter    RAM     RAM     dc002d
 *   C  10-year counter    x (0 for AmigaOS)    RAM     RAM     dc0031
 *   D  MODE register      MODE register        ditto   ditto   dc0035
 *   E  TEST register      TEST register        ditto   ditto   dc0039
 *   F  RESET register     RESET register       ditto   ditto   dc003d
 *
 * Control registers    D3           D2           D1           D0
 * D  MODE register     TIMER_EN     ALARM_EN     MODE_M1      MODE_M0
 * E  TEST register     TEST3        TEST2        TEST1        TEST0
 * F  RESET register    1 Hz         16 Hz        TIMER_RESET  ALARM_RESET
 *
 * D  MODE register     TIMER_EN    ALARM_EN    MODE_M1     MODE_M0
 *      TIMER_EN=1 to enable the RTCc counters
 *                 When this bit is 0, the RTC registers will stop updates.
 *                 This is so a user program can acquire a consistent time.
 *      ALARM_EN=1 to enable alarm output (not connected on Amiga)
 *      M1=0 M0=0  MODE00: Setting and read of time
 *      M1=0 M0=1  MODE01: Setting and read of alarm, 12/24 hour, and leap year
 *      M1=1 M0=0  MODE10: RAM Block10 (12 registers x 4 bits)
 *      M1=1 M0=1  MODE11: RAM Block11 (12 registers x 4 bits)
 *
 *      Documentation implies that setting TIMER_EN=0 for less than a second
 *      will not result in loss of time (the lower order tick still occurs,
 *      and will be applied after TIMER_EN=1)
 *
 * TEST register
 *      Undocumented
 *
 * RESET register
 *      D0=1 reset all alarm registers
 *      D1=1 reset divider stages for second and smaller units
 *      D2=0 16Hz pulse at ALARM output pin
 *      D3=0 1Hz pulse at ALARM output pin
 *
 * 12/24 hour+AM/PM register
 *      D0=1 for 24-hour system; D0=0 for 12-hour system
 *      D1=1 for p.m. (12-hour system); D1=0 for a.m. (12-hour system)
 *
 * Leap year counter
 *      Counter for years since last leap year (valid values 0-3)
 *      00 = This year is a leap year
 *
 *
 * AmigaPCI STM32 magic message interface is on MODE1 register 9
 * When no message is pending from STM32, all reads of MODE 1 register 9
 * will return 0.
 * See ap_cmd.h for additional details.
 */


// GPIO_IDR(A4_PORT);
//
// set 1:
//      GPIO_BSRR(GPIOx) = GPIO_Pins;
// set 0:
//      GPIO_BSRR(GPIOx) = GPIO_Pins << 16;

static inline void
set_rtc_dx_output(void)
{
    /*
     * MODER uses 2 bits for every GPIO.
     *
     * D16_PIN | D17_PIN | D18_PIN | D19_PIN
     * xxxx xxxx 1111 xxxx -> xxxx xxxx xxxx xxxx 0101 0101 xxxx xxxx
     */
    GPIO_MODER(D16_PORT) = (GPIO_MODER(D16_PORT) & ~0x0000ff00) | 0x00005500;
}

static inline void
set_rtc_dx_input(void)
{
    GPIO_MODER(D16_PORT) &= ~0x0000ff00; // (D16_PIN .. D19_PIN) * 2 bits
}

/*
 * The handler below (with reply_advance) is the same as that of the BEC
 * firmware: see amigartc.c for how it deals with back-to-back accesses.
 */
/*
 * Tracks whether the next reply read is expected to be the low nibble (a high
 * nibble has been presented and its low read is still pending). It lets an empty
 * ISR entry -- a read whose _RTCEN had already deasserted when we sampled --
 * tell a missed low read (advance the position) from a missed high read (do
 * not), so a single missed read of either nibble cannot desync the reply.
 */
static volatile uint8_t reply_expect_lo;

/*
 * reply_advance() steps the outbound message to the next byte and pre-loads its
 * two nibbles into the magic registers. Shared by the low-nibble read (when its
 * ISR is caught) and the empty ISR entry a missed low-nibble read still raises,
 * so the send position advances exactly once per byte either way. Inlined into
 * the RAM ISR (small static inline), so it adds no flash access.
 */
static inline void
reply_advance(void)
{
    bec_msg_out += 2;
    if (bec_msg_out < bec_msg_out_max) {
        uint data = bec_msg_outbuf[bec_msg_out / 2];
        rtc_data[1][RP_MAGIC_HI] = data >> 4;
        rtc_data[1][RP_MAGIC_LO] = data & 0xf;
    } else {
        bec_msg_out = 0;  // End of message
        rtc_data[1][RP_MAGIC_HI] = 0;
        rtc_data[1][RP_MAGIC_LO] = 0;
    }
}

void
exti0_isr(void)
{
    uint count = 0;
    uint keep_driving = 0;  // Hold the pre-driven low nibble past this ISR
    uint32_t gpio_value = (volatile uint32_t) GPIO_IDR(A4_PORT);
    uint32_t ngpio_value;

#define exti_reset_request(x) EXTI_PR = x
    exti_reset_request(EXTI0);

    /* This loop can service back-to-back read and write requests */
    while ((gpio_value & RTCEN_PIN) == 0) {
        if (likely(gpio_value & R_WA_PIN)) {
            /* Amiga reading from RP5C01 */
            set_rtc_dx_output();
            uint addr = (gpio_value >> 10) & 0xf;
            uint data = rtc_data[rtc_cur_bank][addr];
            GPIO_BSRR(D16_PORT) = 0x00f00000 | (data << 4);  // Set data pins
            gpio_value = (gpio_value & ~0x00f0) | (data << 4);

            /*
             * Wait for _RTCEN to deassert.
             *
             * The high gap in _RTCEN between two back-to-back accesses (such
             * as the high and low nibble reads of a BEC reply byte) can be
             * shorter than one pass of this polling loop, in which case the
             * loop never sees _RTCEN deassert and keeps waiting right through
             * the next access, with the previous register's data still on the
             * bus. The address lines are watched as well, so that a new
             * access is noticed even when the gap is missed. If it is another
             * read, the new register is driven immediately. The (edge
             * triggered) EXTI for that access remains pending, and is seen
             * as an empty ISR entry after this one returns.
             */
            count = 0;
            while (1) {
                uint32_t ngpio = GPIO_IDR(A4_PORT);
                if (ngpio & RTCEN_PIN)
                    break;
                if (unlikely((ngpio ^ gpio_value) &
                             (A2_PIN | A3_PIN | A4_PIN | A5_PIN | R_WA_PIN))) {
                    if ((ngpio & R_WA_PIN) == 0) {
                        /* Write: stop driving; too late to capture it */
                        set_rtc_dx_input();
                        break;
                    }
                    data = rtc_data[rtc_cur_bank][(ngpio >> 10) & 0xf];
                    GPIO_BSRR(D16_PORT) = 0x00f00000 | (data << 4);
                    gpio_value = (ngpio & ~0x00f0) | (data << 4);
                }
                if (count++ == 100) {
                    break;
                }
            }

            if ((rtc_cur_bank == 1) && (bec_msg_out != 0)) {
                if (addr == RP_MAGIC_LO) {
                    /*
                     * Low nibble read caught: advance to the next byte, then
                     * pre-drive its high nibble and hold the pins, so the
                     * following high read is correct even if its ISR is
                     * late/missed.
                     */
                    reply_advance();
                    if (bec_msg_out != 0) {
                        GPIO_BSRR(D16_PORT) =
                            0x00f00000 | (rtc_data[1][RP_MAGIC_HI] << 4);
                        keep_driving = 1;
                    }
                    reply_expect_lo = 0;
                } else if (addr == RP_MAGIC_HI) {
                    /*
                     * High nibble latched. The matching low read follows only
                     * ~2 us later -- too soon to count on re-entering this ISR
                     * for it -- so pre-drive the low nibble now and hold the
                     * pins, so that read is correct even if its ISR is
                     * late/missed. The position advances on the low read, or on
                     * the empty entry a missed low read still raises.
                     */
                    GPIO_BSRR(D16_PORT) =
                        0x00f00000 | (rtc_data[1][RP_MAGIC_LO] << 4);
                    keep_driving = 1;
                    reply_expect_lo = 1;
                }
            }
        } else {
            /* Amiga writing to RP5C01 */
            uint addr;
            uint data;
            uint bank;

            /* If data pins were being driven, flip them to inputs */
            if ((GPIO_MODER(D16_PORT) & 0x00ff00) != 0) {
                set_rtc_dx_input();  // Stop driving data pins
                __asm__ volatile("dmb");
                gpio_value = GPIO_IDR(A4_PORT);
            }
            addr = (gpio_value >> 10) & 0xf;
            data = (gpio_value >> 4) & 0xf;
            bank = rtc_cur_bank;
            rtc_data[bank][addr] = data & rtc_mask[bank][addr];
            switch (addr) {
                default:
                    if ((bank == 2) || (bank == 3))
                        rtc_ram_touched++;
                    else
                        rtc_touched++;
                    break;
                case 0x0:  // AmigaPCI STM32 message interface
                    if (bank == 1) {
                        bec_msg_inbuf[bec_msg_in / 2] = (data << 4);
                    }
                    break;

                case 0x1:  // AmigaPCI STM32 message interface
                    if (bank == 1) {
                        if (bec_msg_in < 4) {
                            if ((bec_msg_inbuf[bec_msg_in / 2] !=
                                 (bec_magic[bec_msg_in] << 4)) ||
                                (data != bec_magic[bec_msg_in + 1])) {
                                bec_msg_in = 0;
                                break;
                            }
                        }
                        if (bec_msg_in >= ARRAY_SIZE(bec_msg_inbuf) * 2) {
                            /* Length is 16 bits (only [3] was used) */
                            uint expected = BEC_MSG_HDR_LEN +
                                            BEC_MSG_CRC_LEN +
                                            ((bec_msg_inbuf[3] << 8) |
                                             bec_msg_inbuf[4]);
                            if (bec_msg_in / 2 >= expected)
                                break;  // Got message
                            bec_msg_in = 0;
                            break;
                        }
                        bec_msg_inbuf[bec_msg_in / 2] |= data;
                        bec_msg_in += 2;
                        if (bec_msg_in / 2 >=
                            (BEC_MSG_HDR_LEN + BEC_MSG_CRC_LEN)) {
                            uint expected = BEC_MSG_HDR_LEN +
                                            BEC_MSG_CRC_LEN +
                                            ((bec_msg_inbuf[3] << 8) |
                                             bec_msg_inbuf[4]);
                            if (bec_msg_in / 2 >= expected) {
                                /*
                                 * Message complete. It is not processed
                                 * here: see exti1_isr().
                                 */
                                bec_msg_fast_pending = 1;
                                NVIC_ISPR(NVIC_EXTI1_IRQ / 32) =
                                    1U << (NVIC_EXTI1_IRQ % 32);
                            }
                        }
                    }
                    break;
                case 0x0d:  // MODE register
#define RTC_MODE_TIMER_EN    BIT(3)
#define RTC_MODE_TIMER_MODE (BIT(0) | BIT(1))
                    rtc_cur_bank = data & RTC_MODE_TIMER_MODE;
                    rtc_timer_en = data & RTC_MODE_TIMER_EN;
                    rtc_data[0][addr] = data;
                    rtc_data[1][addr] = data;
                    rtc_data[2][addr] = data;
                    rtc_data[3][addr] = data;
                    break;
                case 0x0e:  // TEST register
                    break;
                case 0x0f:  // RESET register
                    if (data & BIT(0)) {
                        /* Reset alarm registers */
                        rtc_data[0][0xd] &= ~BIT(2);  // ALARM_EN
                        rtc_data[1][0xd]  = rtc_data[0][0xd];
                        rtc_data[2][0xd]  = rtc_data[0][0xd];
                        rtc_data[3][0xd]  = rtc_data[0][0xd];
                        rtc_data[1][0x2]  = 0;  // 1-minute alarm
                        rtc_data[1][0x3]  = 0;  // 10-minute alarm
                        rtc_data[1][0x4]  = 0;  // 1-hour alarm
                        rtc_data[1][0x5]  = 0;  // 10-hour alarm
                        rtc_data[1][0x6]  = 0;  // day-of-week alarm
                        rtc_data[1][0x7]  = 0;  // 1-day alarm
                        rtc_data[1][0x8]  = 0;  // 10-day alarm
                    }
                    /*
                     * BIT(1) resets the RP5C01 divider stages for second
                     * and smaller units, which have no state to reset here.
                     * AmigaOS (battclock.resource) sets this bit every time
                     * it writes the clock, so it must not be handled as a
                     * reset of the Amiga: amigartc_reset() discards a BEC
                     * message reply which the Amiga has not yet read.
                     */
                    break;
            }

            /*
             * No busy-wait for _RTCEN to deassert on writes: the address and
             * data were already sampled at ISR entry, and EXTI0 is edge
             * triggered with its pending bit cleared above, so returning while
             * _RTCEN is still low cannot re-trigger this access. Waiting here
             * only kept the ISR busy through the (very short) next access,
             * which is how the following low nibble was missed on a late entry
             * ("Msg in timeout: got 1032 of 1033"). The read path still waits,
             * because it must hold the driven data until the Amiga latches it.
             */
        }
#ifdef INTERRUPT_CAPTURE_RP5C01
        amigartc_cap[amigartc_prod] = gpio_value;
        amigartc_tick[amigartc_prod] = TIM_CNT(TIM2);
        amigartc_prod = (amigartc_prod + 1) % ARRAY_SIZE(amigartc_cap);
#endif
        if (!keep_driving)
            set_rtc_dx_input();  // Stop driving data pins
        return;

        gpio_value = ngpio_value;
        if ((GPIO_IDR(STMRSTA_PORT) & STMRSTA_PIN) == 0) {
            break;  // Amiga in reset or off -- stop interrupt service
        }
    }

    /*
     * Reached only on an "empty" entry: the EXTI fired but _RTCEN was already
     * deasserted when we sampled, so the loop body ran zero times -- a read we
     * were too late to service. Its value was already correct, because the
     * previous reply read pre-drove the nibble this one wanted and held the
     * pins; all that remains is to keep the send position in step.
     * reply_expect_lo says which nibble was missed: a low read advances to the
     * next byte (and we pre-drive that byte's high nibble for the read after);
     * a missed high read must NOT advance (we pre-drive this byte's low nibble
     * for the low read still to come). This way a single missed read of either
     * nibble cannot desync or corrupt the stream.
     */
    if ((rtc_cur_bank == 1) && (bec_msg_out != 0)) {
        if (reply_expect_lo) {
            reply_advance();
            reply_expect_lo = 0;
            if (bec_msg_out != 0) {
                set_rtc_dx_output();
                GPIO_BSRR(D16_PORT) =
                    0x00f00000 | (rtc_data[1][RP_MAGIC_HI] << 4);
                keep_driving = 1;
            }
        } else {
            set_rtc_dx_output();
            GPIO_BSRR(D16_PORT) =
                0x00f00000 | (rtc_data[1][RP_MAGIC_LO] << 4);
            keep_driving = 1;
            reply_expect_lo = 1;
        }
    }

    if (!keep_driving)
        set_rtc_dx_input();  // Stop driving data pins
}

/*
 * exti1_isr() processes a complete message from the Amiga. It is not an
 * interrupt from a pin: exti0_isr() sets it pending when the last nibble
 * of a message arrives, so that it runs as soon as exti0_isr() returns, at
 * a lower priority. RP5C01 accesses would not be serviced while a message
 * is processed in exti0_isr(), and the Amiga reads and writes the RP5C01
 * mode register right after the last nibble (see amigartc.c).
 */
void
exti1_isr(void)
{
    if (bec_msg_fast_pending == 0)
        return;

    msg_source = 0;
    if (msg_process_fast()) {
        bec_msg_in = 0;
        bec_msg_in_timeout = 0;
    }
    bec_msg_fast_pending = 0;
}

void
amigartc_poll(void)
{
    if (bec_msg_in >= (BEC_MSG_HDR_LEN + BEC_MSG_CRC_LEN) * 2) {
        uint expected = BEC_MSG_HDR_LEN + BEC_MSG_CRC_LEN +
                        ((bec_msg_inbuf[3] << 8) | bec_msg_inbuf[4]);
        if (bec_msg_fast_pending) {
            /* exti1_isr() has not looked at this message yet */
        } else if (bec_msg_in >= expected * 2) {
            msg_process_slow();
            bec_msg_in = 0;
            bec_msg_in_timeout = 0;
        } else if (bec_msg_in_timeout == 0) {
            bec_msg_in_timeout = timer_tick_plus_msec(1000);
        } else if (timer_tick_has_elapsed(bec_msg_in_timeout)) {
            uint pos;
            uart_puts("Msg in timeout: got ");
            uart_puthex(bec_msg_in / 2);
            uart_puts(" of ");
            uart_puthex(expected);
            uart_puts("\n  ");
            for (pos = 0; pos < bec_msg_in / 2; pos++) {
                uart_putchar(' ');
                uart_puthex(bec_msg_inbuf[pos]);
            }
            uart_putchar('\n');
            bec_msg_in_timeout = 0;
            bec_msg_in = 0;
        }
    }
    if ((bec_msg_out != 0) && (bec_msg_out_timeout != 0) &&
        timer_tick_has_elapsed(bec_msg_out_timeout)) {
        uart_puts("Msg out timeout: sent ");
        uart_puthex((bec_msg_out - 1) / 2);
        uart_puts(" of ");
        uart_puthex(bec_msg_out_max / 2);
        uart_putchar('\n');
        /*
         * Discard the reply, including the part of it which is presented
         * in the message registers. Otherwise the Amiga would find the
         * start of this stale reply when it polls for its next one.
         */
        nvic_disable_irq(NVIC_EXTI0_IRQ);
        bec_msg_out = 0;
        rtc_data[1][RP_MAGIC_HI] = 0;
        rtc_data[1][RP_MAGIC_LO] = 0;
        nvic_enable_irq(NVIC_EXTI0_IRQ);
    }
}

/*
 * amigartc_reply_pending() will kick off a message reply by pre-loading
 *                          the first response byte.
 */
void
amigartc_reply_pending(void)
{
    /*
     * The Amiga polls RP_MAGIC_HI, and the RTC read ISR can preempt this:
     * the high nibble (which the Amiga waits for) is stored last.
     */
    reply_expect_lo = 0;  // Amiga polls the high nibble first
    rtc_data[1][RP_MAGIC_LO] = bec_msg_outbuf[0] & 0xf;
    bec_msg_out = 1;
    __asm__ volatile ("dmb" ::: "memory");
    rtc_data[1][RP_MAGIC_HI] = bec_msg_outbuf[0] >> 4;
}

/*
 * amigartc_reset() resets runtime state of the Amiga RTC when the Amiga is
 *                  in reset. It does not clobber the current time.
 */
void
amigartc_reset(void)
{
    uint cur;
    bec_msg_out = 0;
    reply_expect_lo = 0;
    rtc_data[1][RP_MAGIC_HI] = 0;  // BEC message interface
    rtc_data[1][RP_MAGIC_LO] = 0;  // BEC message interface
    for (cur = 0; cur < 4; cur++) {
        rtc_data[cur][0xd] = 8;    // MODE register (clock running)
        rtc_data[cur][0xe] = 0;    // TEST register
        rtc_data[cur][0xf] = 0;    // RESET register
    }
}

void
amigartc_init(void)
{
    rtc_cur_bank    = 0;
    rtc_touched     = 0;
    rtc_ram_touched = 0;
    rtc_timer_en    = 1;

    amigartc_reset();

    rcc_periph_clock_enable(RCC_SYSCFG);

    nvic_set_priority(NVIC_EXTI0_IRQ, 0x10);

    /* Message processing: below EXTI0 (see exti1_isr) */
    nvic_set_priority(NVIC_EXTI1_IRQ, 0x20);
    nvic_enable_irq(NVIC_EXTI1_IRQ);
    nvic_enable_irq(NVIC_EXTI0_IRQ);

    /* Map PB0 to EXTI0 */
    exti_select_source(EXTI0, GPIOB);
    exti_set_trigger(EXTI0, EXTI_TRIGGER_FALLING);
    exti_enable_request(EXTI0);
    exti_reset_request(EXTI0);

    /* Wakeup */
    exti_set_trigger(EXTI22, EXTI_TRIGGER_RISING);
    exti_enable_request(EXTI22);
    exti_reset_request(EXTI22);

    /*
     * EXTI line 0 is connected to GPIO PB0 (_RTCEN) by the above code
     * EXTI line 17 is connected to the RTC Alarm event
     * EXTI line 21 is connected to the RTC Tamper and TimeStamp events
     * EXTI line 22 is connected to the RTC Wakeup event
     *
     * The EXIT 0 (PB0) interrupt is used to handle incoming reads or writes
     * of the emulated RP5C01. This interrupt is handled by exti0_isr().
     *
     * The EXTI 22 (RTC wakeup event) is used to update the RP5C01 emulated
     * registers. This interrupt triggers interrupts to handler rtc_wkup_isr().
     */

    msg_init();
#ifdef INTERRUPT_CAPTURE_RP5C01
    memset(&amigartc_cap, 0xff, sizeof (amigartc_cap));
#endif
}
