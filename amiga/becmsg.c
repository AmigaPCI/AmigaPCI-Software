/*
 * becmsg
 * ------
 * Functions for AmigaPCI BEC messaging.
 *
 * Copyright 2025 Chris Hooper. This program and source may be used
 * and distributed freely, for any purpose which benefits the Amiga
 * community. Commercial use of the binary, source, or algorithms requires
 * prior written approval from Chris Hooper <amiga@cdh.eebugs.com>.
 * All redistributions must retain this Copyright notice.
 *
 * DISCLAIMER: THE SOFTWARE IS PROVIDED "AS-IS", WITHOUT ANY WARRANTY.
 * THE AUTHOR ASSUMES NO LIABILITY FOR ANY DAMAGE ARISING OUT OF THE USE
 * OR MISUSE OF THIS UTILITY OR INFORMATION REPORTED BY THIS UTILITY.
 */

#ifdef BECFS
#include "printf.h"  // becfs has its own printf (and none in the ROM build)
#else
#include <stdio.h>
#endif
#include <stdlib.h>
#include <ctype.h>
#include <string.h>
#include <fcntl.h>
#include <exec/types.h>
#include <clib/dos_protos.h>
#include <inline/timer.h>
#include <inline/exec.h>
#include <inline/dos.h>
#include <exec/execbase.h>
#include <exec/memory.h>
#include <exec/semaphores.h>
#include "util.h"
#include "../fw/bec_cmd.h"
#include "crc32.h"
#include "becmsg.h"

#ifndef ADDR8
#define ADDR8(x)    ((volatile uint8_t *)  ((uintptr_t)(x)))
#define ADDR16(x)   ((volatile uint16_t *) ((uintptr_t)(x)))
#define ADDR32(x)   ((volatile uint32_t *) ((uintptr_t)(x)))
#endif
#ifndef VADDR8
#define VADDR8(x)    ((volatile uint8_t *)  ((uintptr_t)(x)))
#define VADDR16(x)   ((volatile uint16_t *) ((uintptr_t)(x)))
#define VADDR32(x)   ((volatile uint32_t *) ((uintptr_t)(x)))
#endif

/*
 * gcc clib2 headers are bad (for example, no stdint definitions) and are
 * not being included by our build.  Because of that, we need to fix up
 * some stdio definitions.
 */
#ifndef BECFS
extern struct iob ** __iob;
#undef stdout
#define stdout ((FILE *)__iob[1])
#endif

// struct ExecBase *DOSBase;

extern struct ExecBase *SysBase;

/*
 * ULONG has changed from NDK 3.9 to NDK 3.2.
 * However, PRI*32 did not. What is the right way to implement this?
 */
#if INCLUDE_VERSION < 47
#undef PRIu32
#define PRIu32 "lu"
#undef PRId32
#define PRId32 "ld"
#undef PRIx32
#define PRIx32 "lx"
#endif

#define BIT(x) (1U << (x))
#define ARRAY_SIZE(x) ((sizeof (x) / sizeof ((x)[0])))

#define CIAA_PRA      VADDR8(0x00bfe001)  // Port Register A
#define CIAA_PRB      VADDR8(0x00bfe101)  // Port Register B
#define CIAA_DDRA     VADDR8(0x00bfe201)  // Data Direction Register A
#define CIAA_DDRB     VADDR8(0x00bfe301)  // Data Direction Register B
#define CIAA_TALO     VADDR8(0x00bfe401)  // Timer A low byte
#define CIAA_TAHI     VADDR8(0x00bfe501)  // Timer A high byte
#define CIAA_TBLO     VADDR8(0x00bfe601)  // Timer B low byte
#define CIAA_TBHI     VADDR8(0x00bfe701)  // Timer B high byte
#define CIAA_ELSB     VADDR8(0x00bfe801)  // Event counter bits 0-7
#define CIAA_EMID     VADDR8(0x00bfe901)  // Event counter bits 8-15
#define CIAA_EMSB     VADDR8(0x00bfea01)  // Event counter bits 16-23
#define CIAA_RSVD     VADDR8(0x00bfeb01)  // Unused
#define CIAA_SDR      VADDR8(0x00bfec01)  // Serial Port Data register (SDR)
#define CIAA_ICR      VADDR8(0x00bfed01)  // Interrupt Control Register
#define CIAA_CRA      VADDR8(0x00bfee01)  // Control Register A
#define CIAA_CRB      VADDR8(0x00bfef01)  // Control Register B

#define CIA_ICR_TA      BIT(0) // Timer A timeout
#define CIA_ICR_TB      BIT(1) // Timer B timeout
#define CIA_ICR_ALARM   BIT(2) // Alarm
#define CIA_ICR_SP      BIT(3) // Shift register full (input) or empty (output)
#define CIA_ICR_FLAG    BIT(4) // Flag
#define CIA_ICR_IR      BIT(7) // Interrupt request (read)
#define CIA_ICR_SET     BIT(7) // 1=Set 0=Clear (write)

#define CIA_CRA_START   BIT(0) // Start timer
#define CIA_CRA_PBON    BIT(1) // 1=PB6on
#define CIA_CRA_OUTMODE BIT(2) // 0=pulse, 1=toggle
#define CIA_CRA_RUNMODE BIT(3) // 0=continuous, 1=one-shot
#define CIA_CRA_LOAD    BIT(4) // 1=Force load (strobe)
#define CIA_CRA_INMODE  BIT(5) // 0=clock, 1=CNT
#define CIA_CRA_SPMOD   BIT(6) // 0=input, 1=output
#define CIA_CRA_RSVD    BIT(7) // Unused

#define BEC_MSG_INTERFACE_UNKNOWN 0  // Need to determine message interface

extern uint flag_debug;
uint8_t bec_msg_interface = BEC_MSG_INTERFACE_UNKNOWN;
uint16_t bec_rx_timeout = 0;
/*
 * When non-zero, send_rtc_cmd() waits only this many milliseconds for the
 * reply instead of the usual (500 + bec_rx_timeout). Used by the RTC
 * upgrade probe so it fails fast on a machine with no RTC message path.
 */
uint16_t bec_rtc_probe_ms = 0;

/*
 * Keyboard interface transmit (Amiga to BEC) rate: the CIA-A timer A
 * latch which clocks the serial port. The bit rate is
 * E clock / (2 * (bec_kbd_tx_div + 1)): 1 is about 177 kbps, 2 about
 * 118 kbps. 1 is reliable with BEC firmware which runs its keyboard
 * interrupt at the highest priority (older firmware loses about 10% of
 * large messages, which are then retried). 0 reset the Amiga.
 */
uint8_t bec_kbd_tx_div = 1;

/* RTC offsets for Ricoh RP5C01 in AmigaPCI */
#define RP_ONE_SEC   (0x0 * 4 + 1)  // M0 Second One's
#define RP_TEN_SEC   (0x1 * 4 + 1)  // M0 Second Ten's
#define RP_ONE_MIN   (0x2 * 4 + 1)  // M0 Minute One's
#define RP_TEN_MIN   (0x3 * 4 + 1)  // M0 Minute Ten's
#define RP_ONE_HOUR  (0x4 * 4 + 1)  // M0 Hour One's
#define RP_TEN_HOUR  (0x5 * 4 + 1)  // M0 Hour Ten's
#define RP_DOW       (0x6 * 4 + 1)  // M0 Day of Week
#define RP_ONE_DAY   (0x7 * 4 + 1)  // M0 Day of Month One's
#define RP_TEN_DAY   (0x8 * 4 + 1)  // M0 Day of Month Ten's
#define RP_ONE_MONTH (0x9 * 4 + 1)  // M0 Month of Year One's
#define RP_TEN_MONTH (0xa * 4 + 1)  // M0 Month of Year Ten's
#define RP_ONE_YEAR  (0xb * 4 + 1)  // M0 Year of Century One's
#define RP_TEN_YEAR  (0xc * 4 + 1)  // M0 Year of Century Ten's
#define RP_MODE      (0xd * 4 + 1)  // M0 Mode register
#define RP_TEST      (0xe * 4 + 1)  // M0 Test register
#define RP_RESET     (0xf * 4 + 1)  // M0 Reset controller, etc
#define RP_MAGIC     (0x9 * 4 + 1)  // M1 AmigaPCI magic register
#define RP_MAGIC_HI  (0x0 * 4 + 1)  // M1 AmigaPCI magic register hi
#define RP_MAGIC_LO  (0x1 * 4 + 1)  // M1 AmigaPCI magic register lo
#define RP_M1_12_24  (0xa * 4 + 1)  // M1 12/24 Hour select (0=AM, 1=24, 2=PM)
#define RP_M1_LEAP   (0xb * 4 + 1)  // M1 Leap Year Counter (increments w/ year

#define RP_MODE_M0         0      /* Mode 0 */
#define RP_MODE_M1         1      /* Mode 1 */
#define RP_MODE_BLK10      2      /* RAM Block 10 */
#define RP_MODE_BLK11      3      /* RAM Block 11 */
#define RP_MODE_ALARM_EN   BIT(2) /* Alarm Enable */
#define RP_MODE_TIMER_EN   BIT(3) /* Timer Enable */
#define RP_RESET_TIMER_ALL BIT(0) /* Reset all alarm registers */
#define RP_RESET_TIMER_SEC BIT(1) /* Reset divider stage for sec and smaller */
#define RP_RESET_16HZ_OFF  BIT(2) /* Turn off 16Hz clock pulse */
#define RP_RESET_1HZ_OFF   BIT(3) /* Turn off 1Hz clock pulse */

#define RTC_REG(x) (*((volatile uint8_t *) 0xdc0000 + x))

static const uint8_t bec_magic[] = { 0xc, 0xd, 0x6, 0x8 };

#define CIA_USEC(x)      (x * 715909 / 1000000)
#define INTERRUPTS_DISABLE() if (irq_disabled++ == 0) \
                                 Disable()  /* Disable interrupts */
#define INTERRUPTS_ENABLE()  if (--irq_disabled == 0) \
                                 Enable()   /* Enable Interrupts */
extern unsigned int irq_disabled;

uint
cia_ticks(void)
{
    uint8_t hi1;
    uint8_t hi2;
    uint8_t lo;

    hi1 = *CIAA_TBHI;
    lo  = *CIAA_TBLO;
    hi2 = *CIAA_TBHI;

    /*
     * The below operation will provide the same effect as:
     *     if (hi2 != hi1)
     *         lo = 0xff;  // rollover occurred
     */
    lo |= (hi2 - hi1);  // rollover of hi forces lo to 0xff value

    return (lo | (hi2 << 8));
}

void
cia_spin(unsigned int ticks)
{
    uint16_t start = cia_ticks();
    uint16_t now;
    uint16_t diff = 0;

    while (1) {
        now = cia_ticks();

        diff = start - now;
        if (diff >= ticks)
            break;
        ticks -= diff;
        start = now;
        __asm__ __volatile__("nop");
    }
}

#if 0
static inline void
rtc_delay(void)
{
#if 0
//  for (int i = 0; i < 1000; i++)
        __asm("nop");
#endif
#if 0
    __asm("nop");
    __asm("nop");
    __asm("nop");
#endif
}
#else
#define rtc_delay()
#endif

static inline uint8_t
get_nibble_hi(void)
{
    uint8_t data;
    rtc_delay();
    data = RTC_REG(RP_MAGIC_HI) & 0x0f;
    rtc_delay();
    return (data);
}

static inline uint8_t
get_nibble_lo(void)
{
    uint8_t data;
    rtc_delay();
    data = RTC_REG(RP_MAGIC_LO) & 0x0f;
    rtc_delay();
    return (data);
}

static uint8_t
get_byte(void)
{
    return ((get_nibble_hi() << 4) | get_nibble_lo());
}

static void
send_nibble_hi(uint8_t nibble)
{
    rtc_delay();
    RTC_REG(RP_MAGIC_HI) = nibble;
    rtc_delay();
}

static void
send_nibble_lo(uint8_t nibble)
{
    rtc_delay();
    RTC_REG(RP_MAGIC_LO) = nibble;
    rtc_delay();
}

static void
send_byte(uint8_t byte)
{
    send_nibble_hi(byte >> 4);
    send_nibble_lo(byte);
}

static void
cmd_flush(uint long_flush)
{
    uint count;
    uint maxcount = long_flush ? 100 : 10;
    uint retries  = 0;
    for (count = 0; count < maxcount; count++) {
        if (get_nibble_lo() != 0) {
            if (retries++ > 100)
                break;  // Wedged too long
            count = 0;
        }
    }
}

/*
 * RTC message interface and other users of the clock
 * --------------------------------------------------
 * BEC messages go through two otherwise unused registers of RP5C01 register
 * bank 1, so the mode register must select that bank during a message.
 * Other tasks access the clock registers (AmigaOS battclock.resource reads
 * and sets the time in bank 0), and one of them could have been preempted
 * in the middle of its access when a BEC message is sent. If the bank were
 * left changed, the rest of that task's clock access would go to the wrong
 * registers. The mode register is therefore saved before selecting bank 1,
 * and restored before task switching is allowed again. The timer enable
 * and alarm enable bits are not changed, as the BEC takes the setting of
 * timer enable as the completion of a clock update.
 */
#define RTC_MSG_BEGIN(mode)                                             \
    do {                                                                \
        Forbid();                                                       \
        (mode) = RTC_REG(RP_MODE) & 0xf;                                \
        RTC_REG(RP_MODE) = ((mode) & (RP_MODE_TIMER_EN |                \
                                      RP_MODE_ALARM_EN)) | RP_MODE_M1;  \
    } while (0)
#define RTC_MSG_END(mode)                                               \
    do {                                                                \
        RTC_REG(RP_MODE) = (mode);                                      \
        Permit();                                                       \
    } while (0)

static uint
send_rtc_cmd(uint8_t cmd, void *arg, uint16_t arglen,
             void *reply, uint replymax, uint *replyalen)
{
    uint     pos;
    uint     timeout;
    uint8_t *argbuf = arg;
    uint8_t *replybuf = reply;
    uint8_t  got_magic[4];
    uint     bad_magic = 0;
    uint8_t  status;
    uint16_t msglen;
    uint16_t last_tick;
    uint32_t crc;
    uint32_t got_crc;
    uint32_t calc_crc;
    uint8_t  mode;

    RTC_MSG_BEGIN(mode);
    rtc_delay();
    send_nibble_hi(bec_magic[0]);
    send_nibble_lo(bec_magic[1]);
    send_nibble_hi(bec_magic[2]);
    send_nibble_lo(bec_magic[3]);
    send_byte(cmd);
    send_byte(arglen >> 8);
    send_byte(arglen);
    for (pos = 0; pos < arglen; pos++)
        send_byte(argbuf[pos]);
    crc = crc32(0, &cmd, 1);
    crc = crc32(crc, &arglen, 2);
    crc = crc32(crc, argbuf, arglen);
    send_byte(crc >> 24);
    send_byte(crc >> 16);
    send_byte(crc >> 8);
    send_byte(crc);

    /*
     * Give other tasks a chance to run while the BEC processes the message.
     * One of them might access the clock, so the mode register is restored
     * for it here, and then captured again.
     */
    RTC_MSG_END(mode);
    RTC_MSG_BEGIN(mode);

    /* Wait for reply */
    timeout = (bec_rtc_probe_ms ? bec_rtc_probe_ms
                                : (500 + bec_rx_timeout)) << 10;  // Default 500 ms
    last_tick = cia_ticks();
    while (1) {
        uint16_t now_tick = cia_ticks();
        uint16_t diff = last_tick - now_tick;  // CIA timer counts down
        last_tick = now_tick;
        if (diff < 0x8000) {
            if (timeout > diff) {
                timeout -= diff;
            } else {
                RTC_MSG_END(mode);
                return (BEC_STATUS_TIMEOUT);
            }
        }
        if ((got_magic[0] = get_nibble_hi()) == bec_magic[0])
            break;
        cia_spin(CIA_USEC(50));  // Reply-poll granularity (latency vs bus load)
    }

    got_magic[1] = get_nibble_lo();
    got_magic[2] = get_nibble_hi();
    got_magic[3] = get_nibble_lo();

    for (pos = 1; pos < ARRAY_SIZE(bec_magic); pos++)
        if (got_magic[pos] != bec_magic[pos])
            bad_magic++;

    if (bad_magic) {
        cmd_flush(1);
        if (flag_debug) {
            printf("BEC bad magic:");
            for (pos = 0; pos < ARRAY_SIZE(got_magic); pos++)
                printf(" %x", got_magic[pos]);
            printf("\n");
        }
        RTC_MSG_END(mode);
        return (BEC_STATUS_BADMAGIC);
    }

    /* Got magic -- get remainder of message */
    status = get_byte();
    msglen = (uint16_t) get_byte() << 8;
    msglen |= get_byte();
    for (pos = 0; pos < msglen; pos++) {
        if (pos >= replymax)
            (void) get_byte();
        else
            replybuf[pos] = get_byte();
    }

    if (replyalen != NULL)
        *replyalen = msglen;

    if (msglen > replymax) {
        RTC_MSG_END(mode);
        return (BEC_STATUS_REPLYLEN); // Too long; truncated
    }

    /* Get CRC */
    got_crc  = (get_byte() << 24);
    got_crc |= (get_byte() << 16);
    got_crc |= (get_byte() << 8);
    got_crc |= get_byte();

    calc_crc = crc32(0, &status, 1);
    calc_crc = crc32(calc_crc, &msglen, 2);
    calc_crc = crc32(calc_crc, replybuf, msglen);
    if (calc_crc != got_crc)
        cmd_flush(0);  // While the message register bank is still selected
    RTC_MSG_END(mode);

    if (calc_crc != got_crc) {
        if (flag_debug) {
            printf("Bad CRC %08x != calc %08x rc=%x l=%x\n",
                   got_crc, calc_crc, status, msglen);
        }
        return (BEC_STATUS_REPLYCRC);
    }

    return (status);
}

/*
 * Keyboard interface
 * ------------------
 * Messages are sent through the CIA-A serial port, which is also the
 * keyboard input. Interrupts are disabled for the whole exchange, so that
 * keyboard.device does not receive the message bytes, and because the BEC
 * sends the reply without waiting for handshakes.
 *
 * Enabling interrupts while receiving (with only the SP interrupt masked
 * through ciaa.resource) was tried, but crashed the Amiga: CIA-A timer A
 * is borrowed to clock the serial port, and reply bytes were overrun.
 * A per-byte (or per-block) handshake from the Amiga in the BEC reply
 * protocol would be needed for that.
 */
/*
 * wait_cia_txbuf() waits for the CIA to finish sending a byte. It is a
 * tight poll of the ICR, with a timeout counted in polls: the next byte
 * can't be written until this notices, so time spent reading a timer here
 * slows every message. Each poll is a CIA access, which takes at least one
 * E clock (1.4 usec) on any CPU, so KBD_TX_POLLS is at least 84 ms (a
 * byte should take about 45 usec).
 */
#define KBD_TX_POLLS 60000

static uint
wait_cia_txbuf(void)
{
    uint polls = KBD_TX_POLLS;
    while ((*CIAA_ICR & CIA_ICR_SP) == 0) {
        if (--polls == 0) {
            printf("t");
            return (1);
        }
    }
    return (0);
}

static uint
send_kbd_byte(uint8_t data)
{
    *CIAA_SDR = data;
    return (wait_cia_txbuf());
}

/*
 * Timeout for the first byte of a reply, in CIA ticks (about 1.4 usec
 * each).
 * The first byte of a reply may take as long as the BEC needs to do the
 * work (bec_rx_timeout is extended by becfs). The BEC sends the rest of a
 * reply back to back, so a long gap after the first byte means it is not
 * a reply: for example, keyboard sync bits (one every 143 ms) from a BEC
 * which has just restarted. Waiting the full timeout for each of those
 * with interrupts disabled would hang the Amiga.
 */
#define KBD_FIRST_BYTE_TIMEOUT() ((200 + bec_rx_timeout) << 10)  // ~200 ms+

static uint
get_kbd_byte_timeout(uint8_t *data, uint timeout)
{
    uint16_t last_tick;

    /*
     * Poll for the byte first, then start the timeout: the CIA has only
     * one byte of receive buffer, and the BEC may send the bytes of a
     * reply back to back, so the next byte must be read within one byte
     * time (48 usec at the standard rate). A 68000 is too slow to also
     * read the timer (3 CIA accesses) on every poll.
     */
    for (uint n = 0; n < 8; n++) {
        if (*CIAA_ICR & CIA_ICR_SP) {
            *data = *CIAA_SDR;
            return (0);
        }
    }
    last_tick = cia_ticks();
    while (1) {
        uint16_t now_tick;
        uint16_t diff;
        for (uint n = 0; n < 8; n++) {
            if (*CIAA_ICR & CIA_ICR_SP) {
                *data = *CIAA_SDR;
                return (0);
            }
        }
        now_tick = cia_ticks();
        diff = last_tick - now_tick;  // CIA timer counts down
        last_tick = now_tick;
        if (diff < 0x8000) {
            if (timeout > diff)
                timeout -= diff;
            else
                return (1);
        }
    }
}

/*
 * get_kbd_byte() gets the next byte of a reply. The BEC may send the
 * bytes back to back, and the CIA holds only one received byte, so this
 * must be quick on a 68000 (running from chip RAM, slowed by DMA): it is
 * inline, and its timeout is a count of ICR polls instead of timer reads.
 * Each poll is a CIA access, which takes at least one E clock (1.4 usec)
 * on any CPU, so KBD_NEXT_BYTE_POLLS is at least 28 ms.
 */
#define KBD_NEXT_BYTE_POLLS 20000

static inline __attribute__((always_inline)) uint
get_kbd_byte(uint8_t *data)
{
    uint polls = KBD_NEXT_BYTE_POLLS;
    while ((*CIAA_ICR & CIA_ICR_SP) == 0)
        if (--polls == 0)
            return (1);
    *data = *CIAA_SDR;
    return (0);
}

/*
 * kbd_drain
 * ---------
 * Drops the rest of a bad reply. This is bounded: if the BEC keeps
 * sending (for example, keyboard sync bits after it restarted, which
 * never end while interrupts are disabled and keyboard.device can't
 * handshake), waiting for the bytes to stop would hang the Amiga.
 */
static void
kbd_drain(void)
{
    uint    count;
    uint8_t data;

    for (count = 0; count < BEC_MSG_HDR_LEN + BEC_MSG_MAX_PAYLOAD +
                            BEC_MSG_CRC_LEN; count++)
        if (get_kbd_byte(&data) != 0)
            break;
}

#define CUSTOM_INTREQR    VADDR16(0x00dff01e)  // Interrupt request (read)
#define CUSTOM_INTF_PORTS 0x0008               // CIA-A and expansion (level 2)
#define KBD_BUSY_POLLS    4000  // At least 45 ms (11 usec or more per poll)
#define KBD_KEY_USEC      1000  // Wait for a keystroke after a reply

/*
 * kbd_yield is set when the BEC firmware handles BEC_CMD_KBD_YIELD: every
 * request then has that bit set, and when the reply status has
 * BEC_STATUS_KBD_KEY, the BEC sends one keystroke right after the reply.
 * This lets keystrokes through while messages are sent back to back (the
 * BEC otherwise holds them until the message interface is idle, and a
 * key up which is held for long makes the key repeat).
 */
static uint8_t kbd_yield;
static uint8_t kbd_yield_count;  // Messages sent since kbd_yield was cleared

static uint
send_kbd_cmd(uint8_t cmd, void *arg, uint16_t arglen,
         void *reply, uint replymax, uint *replyalen)
{
    uint8_t *argbuf = arg;
    uint8_t *replybuf = reply;
    uint8_t status = BEC_STATUS_TIMEOUT;
    uint8_t data0;
    uint8_t data1;
    uint8_t data2;
    uint8_t data3;
    uint8_t got_magic[2] = { 0, 0 };
    uint32_t got_crc = 0;
    uint32_t calc_crc = 0;
    uint16_t msglen = 0;
    uint     receive_good = 0;
    uint     key_follows = 0;

    if (kbd_yield)
        cmd |= BEC_CMD_KBD_YIELD;

    /*
     * Compute the CRC before sending: on a 68000, the CRC of a large
     * message takes several milliseconds, and a gap that long between
     * bytes makes the BEC drop the partial message (no reply).
     */
    uint32_t crc;
    crc = crc32(0, &cmd, 1);
    crc = crc32(crc, &arglen, 2);
    crc = crc32(crc, argbuf, arglen);

    /*
     * Don't take over the serial port while keyboard.device has work
     * pending: a keystroke which has arrived but whose interrupt has not
     * been serviced yet would be dropped below (the BEC then takes the
     * start of this message as the keystroke's handshake, so the keystroke
     * is lost; a lost key up makes the key repeat until another key is
     * pressed), and a handshake in progress (serial port in output mode)
     * may be timed by keyboard.device with CIA-A timer A, which is
     * borrowed below. Let the interrupts run first. This is bounded, in
     * case another device holds the PORTS interrupt or a program left the
     * serial port in output mode.
     */
    uint8_t cra;
    for (uint polls = 0; ; polls++) {
        Disable();
        cra = *CIAA_CRA;
        if ((polls >= KBD_BUSY_POLLS) ||
            (((cra & CIA_CRA_SPMOD) == 0) &&
             ((*CUSTOM_INTREQR & CUSTOM_INTF_PORTS) == 0)))
            break;
        Enable();
        cia_spin(8);  // About 11 usec
    }
    uint8_t ciatalo = *CIAA_TALO;
    uint8_t ciatahi = *CIAA_TAHI;

    /*
     * Stop timer A, in continuous mode, before writing its latch. The OS
     * may leave timer A in one-shot mode (CRA 0x08), where writing TAHI
     * also starts the timer. It then underflows almost at once, which
     * clears CRA START, and that can happen after the CRA write below
     * (it depends on CIA access timing: seen on a 68000 A500). Timer A
     * would then stay stopped, so the first byte is never shifted out.
     */
    *CIAA_CRA  = 0;
    *CIAA_TALO = bec_kbd_tx_div;  // 1 = about 177 kbps (see bec_kbd_tx_div)
    *CIAA_TAHI = 0;

    /* Set Serial port to output mode; load timer A from the latch */
    *CIAA_CRA = CIA_CRA_SPMOD | CIA_CRA_OUTMODE | CIA_CRA_LOAD |
                CIA_CRA_START;
    (void) *CIAA_ICR;  // Drop any stale SP, so each SP below is a sent byte

    if ((send_kbd_byte(0xcd) == 0) &&
        (send_kbd_byte(0x68) == 0) &&
        (send_kbd_byte(cmd) == 0) &&
        (send_kbd_byte(arglen >> 8) == 0) &&
        (send_kbd_byte(arglen) == 0)) {
        uint     pos;
        for (pos = 0; pos < arglen; pos++)
            if (send_kbd_byte(argbuf[pos]))
                break;
        if ((send_kbd_byte(crc >> 24) == 0) &&
            (send_kbd_byte(crc >> 16) == 0) &&
            (send_kbd_byte(crc >> 8) == 0) &&
            (send_kbd_byte(crc) == 0)) {
        }
    }
    /*
     * SP is set after the last bit of a byte is shifted out. Switch the
     * serial port back to input as soon as possible after that: the BEC
     * sends some replies (such as for BEC_CMD_NOP) only 50 usec after the
     * request. A 68000 took about 135 usec here when this waited with
     * cia_spin(10) and restored timer A first, which lost the start of
     * those replies. SP is set before the final CNT edge, though:
     * switching too soon (2.8 usec after SP) lost the last bit of about
     * 1 in 30 large requests on a 68000. Wait about two bit times (a bit
     * is 2 * (bec_kbd_tx_div + 1) E clocks), counted as CIA accesses,
     * each of which takes at least one E clock.
     */
    for (uint n = 0; n < 8 * (bec_kbd_tx_div + 1); n++)
        (void) *CIAA_CRA;
    /*
     * Receive the reply in input mode, even if keyboard.device had the
     * serial port in output mode (its handshake, which drives KBDATA low)
     * when this started. The original CRA is restored at the end.
     */
    *CIAA_CRA  = cra & ~CIA_CRA_SPMOD;

    /*
     * Drop the SP flag and data of the last byte sent: the SP flag may
     * still be pending, which would make the last request byte appear to
     * be the first byte of the reply.
     */
    (void) *CIAA_ICR;
    (void) *CIAA_SDR;
    *CIAA_TALO = ciatalo;
    *CIAA_TAHI = ciatahi;

    /*
     * Attempt to receive message. No reply at all is BEC_STATUS_TIMEOUT
     * (most likely the BEC didn't receive the request); an incomplete
     * reply is BEC_STATUS_REPLYCRC (see kbd_rate_check()). Only status
     * values which the BEC never sends are used for transfer errors.
     */
    if (get_kbd_byte_timeout(&got_magic[0], KBD_FIRST_BYTE_TIMEOUT()))
        goto kbd_receive_end;  // status is BEC_STATUS_TIMEOUT
    if (get_kbd_byte(&got_magic[1]))
        goto kbd_receive_fail;
    if ((got_magic[0] != 0xcd) || (got_magic[1] != 0x68)) {
        status = BEC_STATUS_BADMAGIC;
        kbd_drain();  // Drop the rest of the reply
        goto kbd_receive_end;
    }
    if (get_kbd_byte(&status) || get_kbd_byte(&data0) || get_kbd_byte(&data1))
        goto kbd_receive_fail;
    msglen = (data0 << 8) | data1;
    if (replyalen != NULL)
        *replyalen = msglen;
    if (msglen > BEC_MSG_MAX_PAYLOAD) {
        status = BEC_STATUS_REPLYLEN;
        kbd_drain();  // Drop the rest of the reply
        goto kbd_receive_end;
    }
    for (uint pos = 0; pos < msglen; pos++) {
        if (get_kbd_byte(&data0)) {
kbd_receive_fail:
            /* Reply incomplete: the request may be re-sent */
            status = BEC_STATUS_REPLYCRC;
            goto kbd_receive_end;
        }
        if (pos < replymax)
            replybuf[pos] = data0;
    }

    /* Get message CRC */
    if (get_kbd_byte(&data0) || get_kbd_byte(&data1) ||
        get_kbd_byte(&data2) || get_kbd_byte(&data3)) {
        goto kbd_receive_fail;
    }
    got_crc = (data0 << 24) | (data1 << 16) | (data2 << 8) | data3;
    receive_good = 1;

    /*
     * Check the CRC before enabling interrupts. A damaged header can give
     * a shorter length than the BEC is sending: the rest of the reply must
     * be dropped here, or keyboard.device would take it as keystrokes
     * (which may include a reset), and its handshake (KBDATA low) would
     * damage the reply and the following messages.
     */
    if (msglen <= replymax) {
        calc_crc = crc32(0, &status, 1);
        calc_crc = crc32(calc_crc, &msglen, 2);
        calc_crc = crc32(calc_crc, replybuf, msglen);
        if (calc_crc != got_crc)
            kbd_drain();
        else if (status & BEC_STATUS_KBD_KEY)
            key_follows = 1;
    }

kbd_receive_end:
    *CIAA_CRA = cra;  // Restore Serial port
    if (key_follows) {
        /*
         * The BEC sends one keystroke right after this reply: it starts
         * 100 usec after the reply and takes about 500 usec. Wait until
         * it has arrived, and leave it (and its CIA-A interrupt, which
         * must not be read here as that would clear it) for
         * keyboard.device. The next message waits for the handshake to
         * end (see above). The PORTS interrupt request can't be used to
         * tell when the keystroke has arrived, as other devices share it.
         */
        cia_spin(CIA_USEC(KBD_KEY_USEC));
    } else {
        cia_spin(100);
        (void) *CIAA_SDR;
        (void) *CIAA_ICR;
    }
    Enable();

    if (receive_good) {
        status &= ~BEC_STATUS_KBD_KEY;
        if (msglen > replymax)
            return (BEC_STATUS_REPLYLEN);  // Truncated: can't check CRC
        if (calc_crc != got_crc) {
            printf("CRC %08x != expected %08x\n", calc_crc, got_crc);
            status = BEC_STATUS_REPLYCRC;
        }
    } else if (status == BEC_STATUS_BADMAGIC) {
        printf("Bad magic %02x %02x\n", got_magic[0], got_magic[1]);
    } else if (status == BEC_STATUS_REPLYLEN) {
        printf("Bad msglen %02x\n", msglen);
    }
    return (status);
}

#define KBD_ERR_LIMIT 40
static uint16_t kbd_rx_score;
static void kbd_rate_check(uint rc, uint arglen, uint replylen);
static uint8_t kbd_rx_reduced;  // BEC was asked for BKR_RATE_REDUCED

static uint8_t
determine_msg_interface(void)
{
    uint rc;
    uint replylen;

    /* Attempt message through RTC */
    rc = send_rtc_cmd(BEC_CMD_NOP, NULL, 0, NULL, 0, &replylen);
    if (rc == 0)
        return (BEC_MSG_INTERFACE_RTC);

    /*
     * A 68000 or 68010 can't receive replies at the standard rate (bit
     * errors seen on an A500), so on one, ask for the reduced rate in the
     * first message. Its reply comes from the BEC's slow path, which
     * gives the CPU time to switch to receive. Current BEC firmware
     * replies at the new rate; older firmware replied at the old rate,
     * so the request is re-sent if the reply is damaged (harmless).
     * Older firmware (no rate change) and the BEC firmware updater
     * reply UNKCMD.
     */
    if ((SysBase->AttnFlags & AFF_68020) == 0) {
        uint8_t rate = BKR_RATE_REDUCED;
        uint    tries;
        for (tries = 0; tries < 4; tries++) {
            rc = send_kbd_cmd(BEC_CMD_KBD_RATE, &rate, 1, NULL, 0, &replylen);
            if ((rc == BEC_STATUS_OK) || (rc == BEC_STATUS_UNKCMD)) {
                kbd_rx_reduced = 1;
                if (rc == BEC_STATUS_OK)
                    kbd_yield = 1;  // Cleared again on UNKCMD (send_cmd)
                return (BEC_MSG_INTERFACE_KBD);
            }
            if (rc == BEC_STATUS_TIMEOUT)
                break;  // No BEC on the keyboard interface
        }
    }

    /*
     * Attempt message through keyboard, asking for keystrokes to be sent
     * after replies. Firmware which doesn't know BEC_CMD_KBD_YIELD (and
     * the BEC firmware updater) replies UNKCMD: the BEC is there.
     */
    kbd_yield = 1;
    rc = send_kbd_cmd(BEC_CMD_NOP, NULL, 0, NULL, 0, &replylen);
    if (rc == BEC_STATUS_UNKCMD) {
        kbd_yield = 0;
        return (BEC_MSG_INTERFACE_KBD);
    }
    if (rc == 0)
        return (BEC_MSG_INTERFACE_KBD);
    if ((rc == BEC_STATUS_REPLYCRC) || (rc == BEC_STATUS_BADMAGIC)) {
        /*
         * A damaged reply: the BEC is there, but its reply rate is too
         * fast for this Amiga. Ask for the reduced rate right away.
         */
        if (flag_debug)
            printf("BEC keyboard interface: reply error %u at detection\n", rc);
        kbd_rx_score = KBD_ERR_LIMIT;
        kbd_rate_check(rc, 0, 0);
        return (BEC_MSG_INTERFACE_KBD);
    }

    kbd_yield = 0;
    return (BEC_MSG_INTERFACE_UNKNOWN);
}

/*
 * bec_msg_lock
 * ------------
 * Returns the system-wide semaphore which serializes BEC messages between
 * programs (for example, becfs and bec), creating it if this is the first
 * program to send a message. A message exchange from one program must not
 * be interleaved with that of another, or both get the wrong reply. The
 * semaphore is never freed, as other programs may be using it.
 */
#define BEC_MSG_SEMAPHORE_NAME "AmigaPCI BEC messages"
static struct SignalSemaphore *
bec_msg_lock(void)
{
    static struct SignalSemaphore *sem;

    if (sem == NULL) {
        Forbid();
        sem = FindSemaphore((STRPTR) BEC_MSG_SEMAPHORE_NAME);
        if (sem == NULL) {
            sem = AllocMem(sizeof (*sem) + sizeof (BEC_MSG_SEMAPHORE_NAME),
                           MEMF_PUBLIC | MEMF_CLEAR);
            if (sem != NULL) {
                char *name = (char *) (sem + 1);
                strcpy(name, BEC_MSG_SEMAPHORE_NAME);
                sem->ss_Link.ln_Name = name;
                sem->ss_Link.ln_Pri  = 0;
                AddSemaphore(sem);
            }
        }
        Permit();
    }
    return (sem);
}

/*
 * Keyboard interface rate back-off
 * --------------------------------
 * The keyboard interface runs faster than its original rates in both
 * directions: the Amiga sends at bec_kbd_tx_div 1 (about 177 kbps) and
 * the BEC replies at BKR_RATE_STANDARD (about 167 kbps). If either
 * direction sees too many errors, it backs off to the next slower rate
 * (bec_kbd_tx_div 2, or BKR_RATE_REDUCED) for the rest of this program's
 * run. Errors are scored: each adds KBD_ERR_COST (or KBD_LOST_COST for a
 * lost request), and each good message subtracts 1. Only messages with at
 * least KBD_GOOD_MIN bytes of data in that direction count as good: most
 * errors are in large messages, and small ones (such as BEC_CMD_UPTIME,
 * which bec sends between others) would otherwise hide a steady error
 * rate (an A3000 saw 1 in 6 damaged 256-byte replies at the standard
 * rate, and none at the reduced rate). The limit is reached by about 5
 * damaged messages in quick succession or a sustained rate of more than
 * about 1 in 8; or by 2 lost requests in quick succession or a sustained
 * rate of more than about 1 in 32. A lost request is costly: the Amiga
 * waits for the reply until it times out.
 *
 * Errors are attributed to a direction by their status:
 *   Amiga to BEC: BEC_STATUS_CRC (the BEC got a damaged request) and
 *                 BEC_STATUS_TIMEOUT (no reply: the request was lost)
 *   BEC to Amiga: BEC_STATUS_REPLYCRC (damaged or incomplete reply)
 *                 and BEC_STATUS_BADMAGIC
 * These status values never come from the BEC itself.
 */
#define KBD_ERR_COST  8
#define KBD_GOOD_MIN  64
#define KBD_LOST_COST 32

static uint16_t kbd_tx_score;

static void
kbd_score(uint16_t *score, uint error, uint len)
{
    if (error)
        *score += error;
    else if ((*score > 0) && (len >= KBD_GOOD_MIN))
        (*score)--;
}

static void
kbd_rate_check(uint rc, uint arglen, uint replylen)
{
    int tx_err = (rc == BEC_STATUS_CRC) || (rc == BEC_STATUS_TIMEOUT);
    int rx_err = (rc == BEC_STATUS_REPLYCRC) || (rc == BEC_STATUS_BADMAGIC);

    kbd_score(&kbd_tx_score, (rc == BEC_STATUS_TIMEOUT) ? KBD_LOST_COST :
                             tx_err ? KBD_ERR_COST : 0, arglen);
    kbd_score(&kbd_rx_score, rx_err ? KBD_ERR_COST : 0, replylen);
    if ((tx_err || rx_err) && (flag_debug > 1))
        printf("BEC keyboard %s error %u (score tx %u rx %u)\n",
               tx_err ? "send" : "reply", rc, kbd_tx_score, kbd_rx_score);

    if ((kbd_tx_score >= KBD_ERR_LIMIT) && (bec_kbd_tx_div < 2)) {
        bec_kbd_tx_div = 2;
        kbd_tx_score = 0;
        if (flag_debug)
            printf("BEC keyboard send errors: reducing rate (div 2)\n");
    }
    if ((kbd_rx_score >= KBD_ERR_LIMIT) && !kbd_rx_reduced) {
        uint8_t rate = BKR_RATE_REDUCED;
        uint    tries;
        uint    rlen;
        kbd_rx_reduced = 1;
        kbd_rx_score = 0;
        if (flag_debug)
            printf("BEC keyboard reply errors: requesting reduced rate\n");
        /*
         * Older BEC firmware switches after replying, at the old rate,
         * so the reply may itself be lost. Sending the request again is
         * harmless.
         */
        for (tries = 0; tries < 4; tries++) {
            uint rc2 = send_kbd_cmd(BEC_CMD_KBD_RATE, &rate, 1, NULL, 0,
                                    &rlen);
            if ((rc2 == BEC_STATUS_OK) || (rc2 == BEC_STATUS_UNKCMD))
                break;  // UNKCMD: older BEC firmware (fixed rate)
        }
    }
}

uint
send_cmd(uint8_t cmd, void *arg, uint16_t arglen,
         void *reply, uint replymax, uint *replyalen)
{
    struct SignalSemaphore *sem = bec_msg_lock();
    uint rc;
    uint rlen = 0;

    if (replyalen == NULL)
        replyalen = &rlen;

    if (sem != NULL)
        ObtainSemaphore(sem);
    if (bec_msg_interface == BEC_MSG_INTERFACE_UNKNOWN)
        bec_msg_interface = determine_msg_interface();

    switch (bec_msg_interface) {
        case BEC_MSG_INTERFACE_KBD:
            if (!kbd_yield && (++kbd_yield_count >= 200)) {
                /*
                 * Check again whether the BEC firmware handles
                 * BEC_CMD_KBD_YIELD: the BEC may have been running its
                 * firmware updater, or older firmware, before.
                 */
                uint len;
                kbd_yield_count = 0;
                kbd_yield = 1;
                if (send_kbd_cmd(BEC_CMD_NOP, NULL, 0, NULL, 0, &len) !=
                    BEC_STATUS_OK)
                    kbd_yield = 0;
            }
            *replyalen = 0;
            rc = send_kbd_cmd(cmd, arg, arglen, reply, replymax, replyalen);
            if ((rc == BEC_STATUS_UNKCMD) && kbd_yield) {
                /* Firmware (or its updater) without BEC_CMD_KBD_YIELD */
                kbd_yield = 0;
                kbd_yield_count = 0;
                *replyalen = 0;
                rc = send_kbd_cmd(cmd, arg, arglen, reply, replymax,
                                  replyalen);
            }
            kbd_rate_check(rc, arglen, *replyalen);
            break;
        case BEC_MSG_INTERFACE_RTC:
            rc = send_rtc_cmd(cmd, arg, arglen, reply, replymax, replyalen);
            break;
        default:
            rc = BEC_STATUS_FAIL;
            break;
    }
    if (sem != NULL)
        ReleaseSemaphore(sem);
    return (rc);
}

/*
 * bec_msg_rtc_upgrade
 * -------------------
 * If the message interface is currently the (slow) keyboard interface,
 * probe the (fast) RTC interface once and switch to it if it answers.
 *
 * The interface is chosen once, on first contact, and then cached. If the
 * RTC path was momentarily unavailable then (for example becfs was started
 * while the BEC was resetting), the keyboard interface is picked and kept,
 * leaving becfs slow for the rest of its run. A caller with a periodic
 * timer (becfs) calls this so it upgrades to RTC once the RTC path appears.
 *
 * The probe uses a short reply timeout so it costs little on a machine with
 * no RTC message path (for example an A4000T), where it simply keeps
 * failing fast and the keyboard interface stays in use.
 *
 * Returns non-zero if the interface is (now) the RTC interface.
 */
int
bec_msg_rtc_upgrade(void)
{
    struct SignalSemaphore *sem;
    uint rc;

    if (bec_msg_interface != BEC_MSG_INTERFACE_KBD)
        return (bec_msg_interface == BEC_MSG_INTERFACE_RTC);

    sem = bec_msg_lock();
    if (sem != NULL)
        ObtainSemaphore(sem);
    if (bec_msg_interface == BEC_MSG_INTERFACE_KBD) {
        bec_rtc_probe_ms = 50;  // RTC NOP replies at once; fail fast if no RTC
        rc = send_rtc_cmd(BEC_CMD_NOP, NULL, 0, NULL, 0, NULL);
        bec_rtc_probe_ms = 0;
        if (rc == 0)
            bec_msg_interface = BEC_MSG_INTERFACE_RTC;
    }
    if (sem != NULL)
        ReleaseSemaphore(sem);
    return (bec_msg_interface == BEC_MSG_INTERFACE_RTC);
}

#define BEC_KBD_DATA_MAX 256  // Preferred payload on the keyboard interface

uint
bec_msg_data_max(void)
{
    if (bec_msg_interface == BEC_MSG_INTERFACE_UNKNOWN) {
        /* Determine the interface (with the message lock held) */
        uint rlen;
        (void) send_cmd(BEC_CMD_NOP, NULL, 0, NULL, 0, &rlen);
    }
    if (bec_msg_interface == BEC_MSG_INTERFACE_KBD)
        return (BEC_KBD_DATA_MAX);
    return (BEC_MSG_MAX_PAYLOAD);
}

uint
send_cmd_retry(uint8_t cmd, void *arg, uint16_t arglen,
               void *reply, uint replymax, uint *replyalen)
{
    uint tries = 10;
    uint rc;

    do {
        rc = send_cmd(cmd, arg, arglen, reply, replymax, replyalen);
        if ((rc != BEC_STATUS_CRC) &&
            (rc != BEC_STATUS_REPLYLEN) &&
            (rc != BEC_STATUS_REPLYCRC) &&
            (rc != BEC_STATUS_BADMAGIC) &&
            (rc != BEC_STATUS_TIMEOUT)) {
            break;
        }
    } while (--tries > 0);
    return (rc);
}

#ifndef NO_DEBUG
static const char *const bec_status_s[] = {
    "OK",                                // BEC_STATUS_OK
    "BEC Failure",                       // BEC_STATUS_FAIL
    "BEC loopback",                      // BEC_STATUS_LOOPBACK
    "BEC detected unknown command",      // BEC_STATUS_UNKCMD
    "BEC reports bad command argument",  // BEC_STATUS_BADARG
    "BEC reports bad length",            // BEC_STATUS_BADLEN
    "BEC reports no data available",     // BEC_STATUS_NODATA
    "BEC reports resource locked",       // BEC_STATUS_LOCKED
    "No response from BEC",              // BEC_STATUS_TIMEOUT
    "BEC response header from BEC",      // BEC_STATUS_BADMAGIC
    "BEC response is too large",         // BEC_STATUS_REPLYLEN
    "BEC response has bad CRC",          // BEC_STATUS_REPLYCRC
    "BEC reports CRC bad",               // BEC_STATUS_CRC
    "End of file",                       // BEC_STATUS_EOF
    "Permission denied",                 // BEC_STATUS_PERM
    "Invalid mode for operation",        // BEC_STATUS_INVALID
    "Directory not empty",               // BEC_STATUS_NOTEMPTY
    "Object does not exist",             // BEC_STATUS_NOEXIST
    "Object already exists",             // BEC_STATUS_EXIST
    "BEC storage not available",         // BEC_STATUS_UNAVAIL
    "Object in use",                     // BEC_STATUS_INUSE
    "Stale handle",                      // BEC_STATUS_STALE
};

/*
 * bec_err
 * -------
 * Converts BEC_STATUS_* value to a readable string
 *
 * status is the error status code to convert.
 */
const char *
bec_err(uint status)
{
    static char buf[64];
    const char *str = "Unknown";

    if (status < ARRAY_SIZE(bec_status_s))
        str = bec_status_s[status];
    sprintf(buf, "%d %s", status, str);
    return (buf);
}
#else
/*
 * Status strings are only used in debug output, which NO_DEBUG builds
 * (becfsrom) don't have. sprintf() would pull most of clib2 stdio into
 * the ROM image.
 */
const char *
bec_err(uint status)
{
    (void) status;
    return ("");
}
#endif
