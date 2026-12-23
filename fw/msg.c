#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "bec_cmd.h"
#include "main.h"
#include "msg.h"
#include "amigartc.h"
#include "keyboard.h"
#include "mouse.h"
#include "config.h"
#include "cmdline.h"
#include "crc32.h"
#include "fan.h"
#include "fs_server.h"
#include "hiden.h"
#include "keyboard.h"
#include "kbrst.h"
#include "pcmds.h"
#include "power.h"
#include "printf.h"
#include "sensor.h"
#include "timer.h"
#include "uart.h"
#include "usb.h"
#include "utils.h"
#include "version.h"
#include <libopencm3/stm32/memorymap.h>

#define SWAP16(x)   __builtin_bswap16(x)
#define SWAP32(x)   __builtin_bswap32(x)
#define SWAP64(x)   __builtin_bswap64(x)

#define FW_READ_MAX 256  // Maximum bytes per BEC_CMD_FW_READ
#define SENSORS_MAX 7    // Maximum sensors per BEC_CMD_SENSORS reply

/* Must match the m68k layout, which has only 2-byte alignment */
CC_ASSERT_SIZE(bec_sensors_t, 36);

/* Linker script symbol: value is the firmware image size in flash */
extern uint8_t _fw_size;

static const uint8_t testpatt_reply[] = {
    0xaa, 0x55, 0xcc, 0x33,
    0xee, 0x11, 0xff, 0x00,
    0x01, 0x02, 0x04, 0x08,
    0x10, 0x20, 0x40, 0x80,
    0xfe, 0xfd, 0xfb, 0xf7,
    0xef, 0xdf, 0xbf, 0x7f,
};

uint8_t msg_source;  // 0 = RTC, 1 = Keyboard
static uint8_t msg_kbd_yield;  // Request had BEC_CMD_KBD_YIELD

static void
msg_reply(uint rstatus, uint rlen1, const void *data1,
                        uint rlen2, const void *data2)
{
    uint32_t crc;
    uint rlen = rlen1 + rlen2;

    if (rlen + BEC_MSG_HDR_LEN + BEC_MSG_CRC_LEN > sizeof (bec_msg_outbuf)) {
        printf("msg len %x too long to send: %u\n",
               rlen, sizeof (bec_msg_outbuf));
        return;
    }
    bec_msg_out = 0;
    bec_msg_outbuf[0] = 0xcd;  // bec_magic
    bec_msg_outbuf[1] = 0x68;  // bec_magic
    if ((msg_source == 1) && msg_kbd_yield) {
        /* One keystroke may follow the reply to this request */
        msg_kbd_yield = 0;
        if (keyboard_yield_ready()) {
            rstatus |= BEC_STATUS_KBD_KEY;
            keyboard_yield_req = 1;
        }
    }
    bec_msg_outbuf[2] = rstatus;
    bec_msg_outbuf[3] = (uint8_t) (rlen >> 8);
    bec_msg_outbuf[4] = (uint8_t) rlen;
    if (rlen1 > 0)
        memcpy(&bec_msg_outbuf[5], data1, rlen1);
    if (rlen2 > 0)
        memcpy(&bec_msg_outbuf[5] + rlen1, data2, rlen2);

    /* CRC includes cmd + length + data */
    crc = crc32(0, bec_msg_outbuf + 2, rlen + BEC_MSG_HDR_LEN - 2);
    crc = SWAP32(crc);
    memcpy(&bec_msg_outbuf[BEC_MSG_HDR_LEN + rlen], &crc, BEC_MSG_CRC_LEN);

    if (msg_source == 1) {
        /* Reply is via keyboard byte sequence */
        bec_msg_out_max = (rlen + BEC_MSG_HDR_LEN + BEC_MSG_CRC_LEN);
        keyboard_reply_msg();
        return;
    }

    bec_msg_out_max = (rlen + BEC_MSG_HDR_LEN + BEC_MSG_CRC_LEN) * 2;
    bec_msg_out_timeout = timer_tick_plus_msec(1000);

    /* Kick off reply by pre-loading first response byte */
    amigartc_reply_pending();
}

/*
 * msg_reply_kbd_resend
 * --------------------
 * Tells the Amiga (keyboard interface) to send its message again: the
 * message was damaged by a keystroke which the BEC was sending at the
 * same time. Without a reply, the Amiga would wait for its full reply
 * timeout with interrupts disabled.
 */
void
msg_reply_kbd_resend(void)
{
    msg_source    = 1;
    msg_kbd_yield = 0;
    msg_reply(BEC_STATUS_CRC, 0, NULL, 0, NULL);
}

/*
 * msg_reply_wait
 * --------------
 * Waits for the Amiga to finish reading a reply sent via the RTC interface.
 * A reply via keyboard is already complete when msg_reply() returns.
 */
static void
msg_reply_wait(void)
{
    while (*(volatile uint *) &bec_msg_out != 0)
        if (timer_tick_has_elapsed(bec_msg_out_timeout))
            break;
}

int
msg_process_fast(void)
{
    uint cmd    = bec_msg_inbuf[2];
    uint msglen = (bec_msg_inbuf[3] << 8) | bec_msg_inbuf[4];
    uint pos;
    uint32_t crc_expect;
    uint32_t crc_calc;

    msg_kbd_yield = 0;
    if (BEC_MSG_HDR_LEN + msglen + BEC_MSG_CRC_LEN > sizeof (bec_msg_inbuf)) {
        /* Can't have been received; don't read the CRC past the buffer */
        msg_reply(BEC_STATUS_BADLEN, 0, NULL, 0, NULL);
        return (1);
    }
    memcpy(&crc_expect, bec_msg_inbuf + BEC_MSG_HDR_LEN + msglen,
           sizeof (crc_expect));
    crc_calc = crc32(0, &bec_msg_inbuf[2], BEC_MSG_HDR_LEN - 2 + msglen);
    crc_calc = SWAP32(crc_calc);
    if (crc_expect != crc_calc) {
        msg_reply(BEC_STATUS_CRC, 0, NULL, 0, NULL);
        sprintf(bec_errormsg_delayed,
               "cmd=%02x l=%04x CRC %08lx != calc %08lx",
               cmd, msglen, crc_expect, crc_calc);
        return (1);
    }
    if ((msg_source == 1) && (cmd & BEC_CMD_KBD_YIELD)) {
        /*
         * The CRC has been checked: remove the flag from the message, so
         * that the slow path also sees the command without it.
         */
        cmd &= ~BEC_CMD_KBD_YIELD;
        bec_msg_inbuf[2] = cmd;
        msg_kbd_yield = 1;
        keyboard_yield_msgs++;
    }
    switch (cmd) {
        case BEC_CMD_NULL:
            /* No reply */
            break;
        case BEC_CMD_NOP:
            msg_reply(BEC_STATUS_OK, 0, NULL, 0, NULL);
            break;
        case BEC_CMD_CONS_OUTPUT: {
            /* Output from STM32 */
            uint8_t *buf;
            uint16_t len;
            uint     maxlen = bec_msg_inbuf[BEC_MSG_HDR_LEN];
            len = ami_get_output(&buf, maxlen);
            msg_reply(BEC_STATUS_OK, len, buf, 0, NULL);
            break;
        }
        case BEC_CMD_CONS_INPUT: {
            /* Keystroke input to STM32 */
            for (pos = 0; pos < msglen; pos++)
                ami_rb_put(bec_msg_inbuf[BEC_MSG_HDR_LEN + pos]);
            msg_reply(BEC_STATUS_OK, 0, NULL, 0, NULL);
            break;
        }
        default:
            return (0);  // Push message to processing in the slow path
    }

    /* The message has been processed */
    return (1);
#if 0
    printf("cmd=%02x len=%04x", cmd, msglen);
    for (pos = 0; pos < msglen; pos++)
        printf(" %02x", bec_msg_inbuf[4 + pos]);
    printf("\n");
#endif
}

static void
msg_get_map_reply(bec_keymap_t *req, void *buf, uint maxcount, uint esize)
{
    uint count = req->bkm_count;
    uint start = req->bkm_start;

    if (start > maxcount) {
        msg_reply(BEC_STATUS_BADARG, 0, NULL, 0, NULL);
        return;
    }

    /* Limit count to not exceed BEC message maximum size */
    if (count > 60)
        count = 60;

    if (count > maxcount - start)
        count = maxcount - start;  // Don't send past the end
    req->bkm_len   = esize;
    req->bkm_count = count;

    msg_reply(BEC_STATUS_OK, sizeof (*req), req,
              count * req->bkm_len, (uint8_t *)buf + start * esize);
}

static void
msg_set_map_reply(bec_keymap_t *req, uint msglen, void *buf, uint maxcount,
                  uint esize, uint save_settings)
{
    uint8_t *data    = (void *) (req + 1);
    uint     maxkeys = req->bkm_len;
    uint     count   = req->bkm_count;
    uint     start   = req->bkm_start;
    uint     key;
    uint8_t *bufptr;

    if (start > maxcount) {
        msg_reply(BEC_STATUS_BADARG, 0, NULL, 0, NULL);
        return;
    }
    if (((count != 0) && (maxkeys == 0)) ||
        (count * maxkeys > msglen - sizeof (*req))) {
        msg_reply(BEC_STATUS_BADLEN, 0, NULL, 0, NULL);
        return;
    }

    if (count > maxcount - start)
        count = maxcount - start;  // Don't receive past the end

    bufptr = (uint8_t *)buf + start * esize;
    while (count-- > 0) {
        for (key = 0; key < maxkeys; key++) {
            if (key >= esize)
                break;
            *(bufptr++) = data[key];
        }
        for (; key < esize; key++)
            *(bufptr++) = 0;
        data += maxkeys;
    }
    if (save_settings)
        config_updated();
    msg_reply(BEC_STATUS_OK, 0, NULL, 0, NULL);
}

/*
 * msg_file_cmd
 * ------------
 * Processes a file storage request, or re-sends the reply to the previous
 * request if this one is a re-send of it (see BEC_CMD_FSEQ in bec_cmd.h).
 */
static void
msg_file_cmd(uint cmdbyte, uint msglen)
{
    static uint8_t  last_valid;
    static uint8_t  last_cmdbyte;
    static uint8_t  last_status;
    static uint16_t last_msglen;
    static uint16_t last_rlen;
    static uint32_t last_crc;
    static uint8_t  last_reply[BEC_MSG_MAX_PAYLOAD];
    const void *reply;
    uint32_t    crc;
    uint        rlen;
    uint        rc;

    memcpy(&crc, &bec_msg_inbuf[BEC_MSG_HDR_LEN + msglen], sizeof (crc));
    if (last_valid && (cmdbyte == last_cmdbyte) && (msglen == last_msglen) &&
        (crc == last_crc)) {
        /* Re-sent request: the reply was lost. Don't do it again. */
        msg_reply(last_status, last_rlen, last_reply, 0, NULL);
        return;
    }
    rc = fsrv_cmd(cmdbyte & ~BEC_CMD_FSEQ, &bec_msg_inbuf[BEC_MSG_HDR_LEN],
                  msglen, &reply, &rlen);
    if (rlen > sizeof (last_reply))
        rlen = sizeof (last_reply);
    memcpy(last_reply, reply, rlen);
    last_rlen    = rlen;
    last_status  = rc;
    last_cmdbyte = cmdbyte;
    last_msglen  = msglen;
    last_crc     = crc;
    last_valid   = 1;
    msg_reply(rc, rlen, last_reply, 0, NULL);
}

void
msg_process_slow(void)
{
    /* The message was already CRC-checked in the fast path */
    uint cmd    = bec_msg_inbuf[2];
    uint msglen = (bec_msg_inbuf[3] << 8) | bec_msg_inbuf[4];
    uint pos;

    if (((cmd & ~BEC_CMD_FSEQ) >= BEC_CMD_FOPEN) &&
        ((cmd & ~BEC_CMD_FSEQ) <= BEC_CMD_FSETDATE)) {
        msg_file_cmd(cmd, msglen);
        return;
    }

    switch (cmd) {
        case BEC_CMD_ID: {
            bec_id_t reply;
            uint temp[3];
            memset(&reply, 0, sizeof (reply));
            sscanf(version_str + 8, "%u.%u%n", &temp[0], &temp[1], &pos);
            reply.bid_version[0] = SWAP16(temp[0]);
            reply.bid_version[1] = SWAP16(temp[1]);
            if (pos == 0)
                pos = 18;
            else
                pos += 8 + 7;
            sscanf(version_str + pos, "%04u-%02u-%02u",
                   &temp[0], &temp[1], &temp[2]);
            reply.bid_date[0] = temp[0] / 100;
            reply.bid_date[1] = temp[0] % 100;
            reply.bid_date[2] = temp[1];
            reply.bid_date[3] = temp[2];
            pos += 11;
            sscanf(version_str + pos, "%02u:%02u:%02u",
                   &temp[0], &temp[1], &temp[2]);
            reply.bid_time[0] = temp[0];
            reply.bid_time[1] = temp[1];
            reply.bid_time[2] = temp[2];
            reply.bid_time[3] = 0;
            strcpy(reply.bid_serial, (const char *)cpu_serial_str);
            reply.bid_rev        = SWAP16(0x0002);     // Protocol version 0.2
            reply.bid_features   = SWAP16(BID_FEATURE_CAN_FW_UPDATE |
                                          BID_FEATURE_AC_POWERON);
            reply.bid_board_type = config.board_type;
            reply.bid_board_rev  = config.board_rev;
            strncpy(reply.bid_name, config.name,
                    sizeof (reply.bid_name) - 1);
            reply.bid_size       = SWAP32((uintptr_t) &_fw_size);
            msg_reply(BEC_STATUS_OK, sizeof (reply), &reply, 0, NULL);
            break;
        }
        case BEC_CMD_UPTIME: {
            uint64_t now = timer_tick_get();
            uint64_t usec = timer_tick_to_usec(now);
            usec = SWAP64(usec);  // Big endian format
            msg_reply(BEC_STATUS_OK, sizeof (usec), &usec, 0, NULL);
            break;
        }
        case BEC_CMD_TESTPATT:
            msg_reply(BEC_STATUS_OK, sizeof (testpatt_reply), &testpatt_reply,
                      0, NULL);
            break;
        case BEC_CMD_LOOPBACK:
            msg_reply(cmd, msglen, bec_msg_inbuf + BEC_MSG_HDR_LEN, 0, NULL);
            break;
        case BEC_CMD_GET_MAP: {
            bec_keymap_t *req = (void *) &bec_msg_inbuf[BEC_MSG_HDR_LEN];
            uint count;
            uint start;
            uint8_t buf[64];

            if (msglen < sizeof (*req)) {
                msg_reply(BEC_STATUS_BADLEN, 0, NULL, 0, NULL);
                break;
            }
            count = req->bkm_count;
            start = req->bkm_start;

            /* Send max 240 bytes at a time (plus reply struct) */
            if (count > 240 / sizeof (config.keymap[0]))
                count = 240 / sizeof (config.keymap[0]);

            switch (req->bkm_which) {
                case BKM_WHICH_KEYMAP:
                    msg_get_map_reply(req, config.keymap,
                                      ARRAY_SIZE(config.keymap),
                                      sizeof (config.keymap[0]));

                    break;
                case BKM_WHICH_BUTTONMAP:
                    msg_get_map_reply(req, config.buttonmap,
                                      ARRAY_SIZE(config.buttonmap),
                                      sizeof (config.buttonmap[0]));
                    break;
                case BKM_WHICH_MOUSE_SPEED:
                case BKM_WHICH_TMOUSE_SPEED:
                    msg_get_map_reply(req, &config.amouse_div_x, 8, 1);
                    break;
                case BKM_WHICH_DEF_KEYMAP:
                    if (start > ARRAY_SIZE(config.keymap))
                        goto bad_arg;
                    if (count > ARRAY_SIZE(config.keymap) - start)
                        count = ARRAY_SIZE(config.keymap) - start;
                    if (count > ARRAY_SIZE(buf))
                        count = ARRAY_SIZE(buf);
                    keyboard_get_default_keys(start, count, buf);
                    req->bkm_len   = 1;
                    req->bkm_count = count;
                    msg_reply(BEC_STATUS_OK, sizeof (*req), req, count, buf);
                    break;
                case BKM_WHICH_DEF_BUTTONMAP:
                    if (start > ARRAY_SIZE(config.buttonmap))
                        goto bad_arg;
                    if (count > ARRAY_SIZE(config.buttonmap) - start)
                        count = ARRAY_SIZE(config.buttonmap) - start;
                    if (count > ARRAY_SIZE(buf))
                        count = ARRAY_SIZE(buf);
                    mouse_get_default_buttons(start, count, buf);
                    req->bkm_len   = 1;
                    req->bkm_count = count;
                    msg_reply(BEC_STATUS_OK, sizeof (*req), req, count, buf);
                    break;
                default:
bad_arg:
                    msg_reply(BEC_STATUS_BADARG, 0, NULL, 0, NULL);
                    break;
            }
            break;
        }
        case BEC_CMD_SET_MAP: {
            bec_keymap_t *req = (void *) &bec_msg_inbuf[BEC_MSG_HDR_LEN];

            if (msglen < sizeof (*req)) {
                msg_reply(BEC_STATUS_BADLEN, 0, NULL, 0, NULL);
                break;
            }

            switch (req->bkm_which) {
                case BKM_WHICH_KEYMAP:
                    msg_set_map_reply(req, msglen, config.keymap,
                                      ARRAY_SIZE(config.keymap),
                                      sizeof (config.keymap[0]), 1);
                    break;
                case BKM_WHICH_BUTTONMAP:
                    msg_set_map_reply(req, msglen, config.buttonmap,
                                      ARRAY_SIZE(config.buttonmap),
                                      sizeof (config.buttonmap[0]), 1);
                    break;
                case BKM_WHICH_MOUSE_SPEED:
                    msg_set_map_reply(req, msglen, &config.amouse_div_x,
                                      8, 1, 1);
                    break;
                case BKM_WHICH_TMOUSE_SPEED:
                    msg_set_map_reply(req, msglen, &config.amouse_div_x,
                                      8, 1, 0);
                    break;
                default:
                    goto bad_arg;
            }
            break;
        }
        case BEC_CMD_POLL_INPUT: {
            bec_poll_t *req = (void *) &bec_msg_inbuf[BEC_MSG_HDR_LEN];
            uint16_t repbuf[32];
            uint count;
            switch (req->bp_source) {
                case BP_SOURCE_NONE:
                case BP_SOURCE_HID_SCANCODE:
                case BP_SOURCE_AMIGA_SCANCODE:
                    break;
                default:
                    goto bad_arg;
            }
            if (req->bp_timeout) {
                uint16_t timeout = SWAP16(req->bp_timeout);
                keyboard_cap_timeout = timer_tick_plus_msec(timeout);
                keyboard_cap_src_req = req->bp_source;
            } else {
                keyboard_cap_timeout = 0;
                keyboard_cap_src_req = 0;
                req->bp_count = 0;
            }
            count = req->bp_count;
            if (count > ARRAY_SIZE(repbuf))
                count = ARRAY_SIZE(repbuf);
            count = keyboard_get_capture(count, repbuf);
            req->bp_count = count;
            msg_reply(BEC_STATUS_OK, sizeof (*req), req, count * 2, repbuf);
            break;
        }
        case BEC_CMD_SET: {
            /*
             * The request is the NUL-terminated name of the setting,
             * followed by its NUL-terminated value.
             */
            const char *what = (const char *) &bec_msg_inbuf[BEC_MSG_HDR_LEN];
            const char *value;
            uint whatlen;

            if ((msglen < 2) || (what[msglen - 1] != '\0')) {
                msg_reply(BEC_STATUS_BADLEN, 0, NULL, 0, NULL);
                break;
            }
            whatlen = strlen(what);
            if (whatlen + 2 > msglen)
                goto bad_arg;  // No value
            value = what + whatlen + 1;

            if (strcmp(what, "name") == 0) {
                /* The board name must fit in bid_name of bec_id_t */
                if (strlen(value) >= sizeof (((bec_id_t *) NULL)->bid_name))
                    goto bad_arg;
                if (strcmp(config.name, value) != 0) {
                    memset(config.name, 0, sizeof (config.name));
                    strcpy(config.name, value);
                    config_updated();
                }
                msg_reply(BEC_STATUS_OK, 0, NULL, 0, NULL);
                break;
            }
            goto bad_arg;
        }
        case BEC_CMD_FW_UNLOCK:
            fsrv_sync_all();  // Flush files open for write
            msg_reply(BEC_STATUS_OK, 0, NULL, 0, NULL);
            timer_delay_msec(10);
            reset_update();
            break;
        case BEC_CMD_FW_LOCK:
            msg_reply(BEC_STATUS_BADARG, 0, NULL, 0, NULL);  // Already locked
            break;
        case BEC_CMD_SENSORS: {
            bec_sensors_t reply[SENSORS_MAX];
            sensor_info_t info;
            uint start = (msglen > 0) ? bec_msg_inbuf[BEC_MSG_HDR_LEN] : 0;
            uint count;

            memset(reply, 0, sizeof (reply));
            for (count = 0; count < SENSORS_MAX; count++) {
                bec_sensors_t *bs = &reply[count];
                if (sensor_get_info(start + count, &info) != 0)
                    break;
                strncpy(bs->bs_name, info.si_name, sizeof (bs->bs_name) - 1);
                bs->bs_reading = SWAP32(info.si_reading);
                bs->bs_warn_lo = SWAP32(info.si_limit_min);
                bs->bs_warn_hi = SWAP32(info.si_limit_max);
                bs->bs_type    = info.si_type;
                bs->bs_domain  = info.si_domain;
                bs->bs_state   = SWAP16(info.si_flags);
            }
            msg_reply(BEC_STATUS_OK, count * sizeof (reply[0]), reply,
                      0, NULL);
            break;
        }
        case BEC_CMD_CONTROL: {
            uint op;

            if (msglen < 1) {
                msg_reply(BEC_STATUS_BADLEN, 0, NULL, 0, NULL);
                break;
            }
            op = bec_msg_inbuf[BEC_MSG_HDR_LEN];
            if (op == BC_GET) {
                bcg_state_t reply;

                memset(&reply, 0, sizeof (reply));
                reply.bcg_power_state     = power_state;
                reply.bcg_usb_power_state = usb_is_powered;
                reply.bcg_usb_keyboards   = usb_keyboard_count;
                reply.bcg_usb_mice        = usb_mouse_count;
                reply.bcg_usb_joysticks   = usb_joystick_count;
                reply.bcg_hid_enabled     = hiden_is_set;
                if (amiga_keyboard_lost_sync)
                    reply.bcg_amiga_kbd_state |= BCG_AKBD_STATE_LOST_SYNC;
                if (amiga_keyboard_has_sync)
                    reply.bcg_amiga_kbd_state |= BCG_AKBD_STATE_HAVE_SYNC;
                if (amiga_keyboard_sent_wake)
                    reply.bcg_amiga_kbd_state |= BCG_AKBD_STATE_SENT_WAKE;
                if (keyboard_cap_src_req != 0)
                    reply.bcg_amiga_kbd_state |= BCG_AKBD_STATE_CAPTURE;
                reply.bcg_ac_poweron = config.ps_on_mode & 1;
                msg_reply(BEC_STATUS_OK, sizeof (reply), &reply, 0, NULL);
                break;
            }
            if ((op < BC_POWER_CYCLE) || (op > BC_POWER_AC_OFF)) {
                msg_reply(BEC_STATUS_BADARG, 0, NULL, 0, NULL);
                break;
            }
            /* Reply first, as some operations reset the Amiga or BEC */
            msg_reply(BEC_STATUS_OK, 0, NULL, 0, NULL);

            switch (op) {
                case BC_POWER_CYCLE:
                    power_set(POWER_STATE_CYCLE);
                    break;
                case BC_POWER_OFF:
                    power_set(POWER_STATE_OFF);
                    break;
                case BC_RESET_AMIGA:
                    kbrst_amiga(0, 0);
                    break;
                case BC_RESET_AMIGA_LONG:
                    kbrst_amiga(0, 1);
                    break;
                case BC_RESET_BEC:
                    msg_reply_wait();
                    shutdown_all();
                    reset_cpu();
                    break;
                case BC_RESET_USB:
                    usb_shutdown(0);
                    timer_delay_msec(100);
                    usb_init();
                    break;
                case BC_POWER_OFF_USB:
                    usb_set_power(0, USB_ROOT_PORT_MASK_BOTH);
                    break;
                case BC_POWER_ON_USB:
                    usb_set_power(1, USB_ROOT_PORT_MASK_BOTH);
                    break;
                case BC_POWER_AC_ON:
                    config.ps_on_mode |= 1;
                    config_updated();
                    break;
                case BC_POWER_AC_OFF:
                    config.ps_on_mode &= ~1;
                    config_updated();
                    break;
            }
            break;
        }
        case BEC_CMD_FAN: {
            bec_fan_t req;
            uint value;

            if (msglen < sizeof (req)) {
                msg_reply(BEC_STATUS_BADLEN, 0, NULL, 0, NULL);
                break;
            }
            /* Request is not 16-bit aligned in the input buffer */
            memcpy(&req, &bec_msg_inbuf[BEC_MSG_HDR_LEN], sizeof (req));
            value = SWAP16(req.bf_value);
            if (req.bf_unused != 0)
                goto bad_arg;

            if (req.bf_fan_op == BF_GET) {
                bec_fan_settings_t reply;

                memset(&reply, 0, sizeof (reply));
                reply.bfs_fan_speed     = config.fan_speed;
                reply.bfs_fan_speed_min = config.fan_speed_min;
                reply.bfs_fan_rpm_max   = SWAP16(config.fan_rpm_max);
                reply.bfs_temp_min      = config.fan_temp_min;
                reply.bfs_temp_max      = config.fan_temp_max;
                msg_reply(BEC_STATUS_OK, sizeof (reply), &reply, 0, NULL);
                break;
            }

            switch (req.bf_fan_op) {
                case BF_SET_SPEED_AUTO:
                    value = BIT(7) | 100;
                    fan_set(value);
                    config.fan_speed = value;
                    break;
                case BF_SET_SPEED_SET:
                    if (value > 100)
                        goto bad_arg;
                    fan_set(value);
                    config.fan_speed = value;
                    break;
                case BF_SET_SPEED_MIN:
                    if (value > 100)
                        goto bad_arg;
                    config.fan_speed_min = value;
                    break;
                case BF_SET_RPM_MAX:
                    config.fan_rpm_max = value;
                    break;
                case BF_SET_TEMP_MIN:
                    if (value > 0xff)
                        goto bad_arg;
                    config.fan_temp_min = value;
                    break;
                case BF_SET_TEMP_MAX:
                    if (value > 0xff)
                        goto bad_arg;
                    config.fan_temp_max = value;
                    break;
                default:
                    goto bad_arg;
            }
            config_updated();
            msg_reply(BEC_STATUS_OK, 0, NULL, 0, NULL);
            break;
        }
        case BEC_CMD_KBD_RATE: {
            uint rate;
            if (msglen < 1) {
                msg_reply(BEC_STATUS_BADLEN, 0, NULL, 0, NULL);
                break;
            }
            rate = bec_msg_inbuf[BEC_MSG_HDR_LEN];
            if (rate > BKR_RATE_LEGACY) {
                msg_reply(BEC_STATUS_BADARG, 0, NULL, 0, NULL);
                break;
            }
            /*
             * Change the rate before replying, so that the reply is
             * already at the new rate (an Amiga which asks for a slower
             * rate may not be able to receive at the current one).
             */
            (void) keyboard_set_msg_rate(rate);
            msg_reply(BEC_STATUS_OK, 0, NULL, 0, NULL);
            break;
        }
        case BEC_CMD_FW_READ: {
            bec_fw_rw_t req;
            uint32_t offset;
            uint32_t len;

            if (msglen < sizeof (req)) {
                msg_reply(BEC_STATUS_BADLEN, 0, NULL, 0, NULL);
                break;
            }
            /* Request is not 32-bit aligned in the input buffer */
            memcpy(&req, &bec_msg_inbuf[BEC_MSG_HDR_LEN], sizeof (req));
            offset = SWAP32(req.bfrw_offset);
            len    = SWAP16(req.bfrw_size);
            if (offset >= fw_info.fi_fw_size) {
                msg_reply(BEC_STATUS_FAIL, 0, NULL, 0, NULL);
                break;
            }
            if (len > FW_READ_MAX)
                len = FW_READ_MAX;
            if (len > fw_info.fi_fw_size - offset)
                len = fw_info.fi_fw_size - offset;
            req.bfrw_size = SWAP16(len);
            msg_reply(BEC_STATUS_OK, sizeof (req), &req,
                      len, (const void *) (FLASH_BASE + offset));
            break;
        }
        case BEC_CMD_FW_WRITE:
            msg_reply(BEC_STATUS_LOCKED, 0, NULL, 0, NULL);
            break;
        default:
            msg_reply(BEC_STATUS_UNKCMD, 0, NULL, 0, NULL);
            break;
    }
}

void
msg_init(void)
{
#if 0
    /* Map PA4 to EXTI4 */
    exti_select_source(EXTI4, GPIOA);
    exti_set_trigger(EXTI4, EXTI_TRIGGER_FALLING);
    exti_enable_request(EXTI4);
    exti_reset_request(EXTI4);
    nvic_set_priority(NVIC_EXTI4_IRQ, 0x10);
    nvic_enable_irq(NVIC_EXTI4_IRQ);
#endif
#if 0
    exti_select_source(EXTI5, GPIOA);
    exti_set_trigger(EXTI5, EXTI_TRIGGER_FALLING);
    exti_enable_request(EXTI5);
    exti_reset_request(EXTI5);
    nvic_set_priority(NVIC_EXTI9_5_IRQ, 0x10);
    nvic_enable_irq(NVIC_EXTI9_5_IRQ);
#endif
}
