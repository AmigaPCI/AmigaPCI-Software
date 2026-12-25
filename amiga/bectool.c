/*
 * BECTool
 * -------
 * Workbench utility for the AmigaPCI STM32 Board Environment Controller
 * (BEC). It shows BEC identification, state, and live sensor readings,
 * allows the board name and fan settings to be changed, provides Amiga
 * power and reset control, and can read, verify, and update BEC firmware.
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
const char *version = "\0$VER: BECTool "VERSION" ("BUILD_DATE") "
                      "\xA9 Chris Hooper";

#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <stdint.h>
#include <stddef.h>
#include <ctype.h>
#include <string.h>
#include <strings.h>
#include <exec/types.h>
#include <exec/execbase.h>
#include <exec/memory.h>
#include <exec/ports.h>
#include <dos/dos.h>
#include <devices/timer.h>
#include <devices/inputevent.h>
#include <intuition/intuition.h>
#include <intuition/gadgetclass.h>
#include <intuition/screens.h>
#include <intuition/sghooks.h>
#include <graphics/gfxbase.h>
#include <graphics/rastport.h>
#include <graphics/text.h>
#include <libraries/gadtools.h>
#include <libraries/asl.h>
#include <workbench/startup.h>
#include <workbench/workbench.h>
#include <utility/hooks.h>
#include <proto/exec.h>
#include <proto/dos.h>
#include <proto/intuition.h>
#include <proto/graphics.h>
#include <proto/gadtools.h>
#include <proto/asl.h>
#include <proto/icon.h>
#include "util.h"
#include "../fw/bec_cmd.h"
#include "becmsg.h"
#include "bec_fw.h"

#ifndef BIT
#define BIT(x) (1U << (x))
#endif
#ifndef ARRAY_SIZE
#define ARRAY_SIZE(x) ((sizeof (x) / sizeof ((x)[0])))
#endif

#define PROGRAM_NAME         "BECTool"
#define RAWKEY_ESC           0x45  // Amiga raw key code of the ESC key
#define ESC_CODE             0x1b  // Gadget end code and vanilla key for ESC

/*
 * Window layout
 * -------------
 * The window is laid out in units of the font cell, so it scales with the
 * font. The system default font (GfxBase->DefaultFont, which is always
 * fixed width) is used when the resulting window fits on the screen.
 * Otherwise the ROM topaz 8 font is used. Coordinates are relative to
 * the inside of the window borders.
 *
 * There are three layout styles, and the first which fits the screen is
 * used. The last fits a 640x200 Workbench with topaz 8.
 *     0  One sensor per row, with limits, normal spacing
 *     1  One sensor per row, with limits, compact spacing
 *     2  Two sensors per row, without limits, compact spacing
 *
 * When the window is zoomed, it becomes a monitor which shows only the
 * BEC uptime, power state, and sensors.
 */
#define WIN_CHARS            74  // Window interior width in characters
#define ID_CHARS             38  // Characters of BEC ID text (left column)
#define STATE_CHARS          34  // Characters of BEC state text (right column)
#define STATUS_CHARS         72  // Characters in the status line
#define LAYOUT_STYLES        3

#define SENSOR_MAX           48  // Maximum sensors displayed
#define SENSOR_DEFAULT        12  // Sensors assumed until BEC is heard from
#define SENSORS_PER_REPLY    16  // Maximum sensors per BEC_CMD_SENSORS reply
#define SENSOR_NAME_CHARS    12
#define SENSOR_READ_CHARS    10
#define SENSOR_STATUS_CHARS  11
#define SENSOR_LIMIT_CHARS   25
#define SENSOR_SEG1_CHARS    (SENSOR_NAME_CHARS + 1 + SENSOR_READ_CHARS + 1)
#define SENSOR_COL_CHARS     (SENSOR_SEG1_CHARS + SENSOR_STATUS_CHARS)
#define SENSOR_ROW_MAX       (SENSOR_COL_CHARS + 1 + SENSOR_LIMIT_CHARS)
#define SENSOR_COL_PITCH      (SENSOR_COL_CHARS + 1)  // Two sensors per row

/* Width of a button which has the specified number of text characters */
#define BUTTON_W(chars)  (((chars) + 2) * lay.fw + 4)

/* Width of an integer gadget which holds the specified number of digits */
#define INTEGER_W(chars) ((chars) * lay.fw + 14)

/* Gadget IDs */
#define GID_NAME             1
#define GID_FAN_SPEED        2
#define GID_FAN_AUTO         3
#define GID_FAN_MIN          4
#define GID_FAN_RPM          5
#define GID_TEMP_MIN         6
#define GID_TEMP_MAX         7
#define GID_SAVE             8
#define GID_RELOAD           9
#define GID_STOP             10

/* Menu item identifiers (stored as GadTools menu item user data) */
#define MENU_ABOUT           1
#define MENU_SAVE            2
#define MENU_RELOAD          3
#define MENU_QUIT            4
#define MENU_FW_WRITE        5
#define MENU_FW_READ         6
#define MENU_FW_VERIFY       7
#define MENU_POWER_OFF       8
#define MENU_POWER_CYCLE     9
#define MENU_USB_CYCLE       10
#define MENU_AC_TOGGLE       11
#define MENU_AC_ON           12
#define MENU_AC_OFF          13
#define MENU_RESET_AMIGA     14
#define MENU_RESET_LONG      15
#define MENU_RESET_BEC       16
#define MENU_RESET_USB       17

/* Positions in the menu strip (see newmenus[]) */
#define MENUNUM_BEC          0
#define MENUNUM_FIRMWARE     1
#define MENUNUM_POWER        2
#define MENUNUM_RESET        3
#define MENUNUM_SAVE         FULLMENUNUM(MENUNUM_BEC, 1, NOSUB)
#define MENUNUM_AC           FULLMENUNUM(MENUNUM_POWER, 4, NOSUB)
#define BOARD_TYPE_AMIGAPCI  1   // bid_board_type of the AmigaPCI
#define BOARD_TYPE_APCIDEV   2   // bid_board_type of the APCIDev
#define NEWMENU_AC           15  // Index of AC poweron entries in newmenus[]

/* Sensor refresh interval, in seconds */
#define REFRESH_RTC          1   // RTC message interface (fast)
#define REFRESH_KBD          5   // Keyboard message interface (slow)
#define REFRESH_MAX          3600
#define OFFLINE_POLLS        2   // Failed polls before BEC is not answering

#define USB_CYCLE_TICKS      100 // USB power off time (2 seconds)
#define FAN_AUTO             BIT(7)  // bfs_fan_speed automatic control

#define SI_BUF(gad) \
        ((char *) ((struct StringInfo *) (gad)->SpecialInfo)->Buffer)

/*
 * The following variables are part of the clib2 runtime configuration.
 * ^C break handling is disabled, and a larger stack than the Workbench
 * default (4096 bytes) is requested for the ASL and DOS calls.
 */
BOOL         __check_abort_enabled = 0;
unsigned int __stack_size          = 16384;

uint         flag_debug = 0;   // Referenced by becmsg.c
unsigned int irq_disabled;     // Referenced by becmsg.c

extern struct ExecBase *SysBase;
struct DosLibrary    *DOSBase;
struct IntuitionBase *IntuitionBase;
struct GfxBase       *GfxBase;
struct Library       *GadToolsBase;
struct Library       *AslBase;
struct Library       *IconBase;

typedef struct {
    WORD ox;            // Left edge of window interior
    WORD oy;            // Top edge of window interior
    WORD fw;            // Font character cell width
    WORD fh;            // Font character cell height
    WORD gh;            // Height of button, string and integer gadgets
    WORD width;         // Window interior width
    WORD inner_h;       // Window interior height
    WORD margin;        // Left and right margin
    WORD id_y;          // Top of BEC ID and state text
    WORD id_row_h;      // BEC ID and state text row pitch
    WORD colb_x;        // Left edge of BEC state text (right column)
    WORD sens_x;        // Sensor table left edge
    WORD sens_y;        // Sensor table top edge
    WORD sens_w;        // Sensor table width
    WORD sens_h;        // Sensor table height
    WORD sens_rows_y;   // Top of first sensor row
    WORD sens_row_h;    // Sensor row pitch
    WORD sens_text_x;   // Left edge of sensor text
    WORD fan_y[2];      // Fan gadget rows
    WORD fan;           // Fan gadgets are present
    WORD stat_y;        // Status text row
    WORD prog_y;        // Progress bar top edge
    WORD prog_x;        // Progress bar left edge
    WORD prog_w;        // Progress bar width (including border)
    WORD prog_h;        // Progress bar height (including border)
    WORD btn_y;         // Save / Reload / Stop row
    uint8_t sens_cols;  // Sensors per row
    uint8_t sens_limits;  // Sensor limits are displayed
    uint8_t sens_rows;  // Rows in the sensor table
    uint8_t monitor;    // Layout is of the (zoomed) monitor window
} layout_t;

/* Settings which may be edited by the user, and are sent on Save */
typedef struct {
    char    name[16];   // Board name
    uint    fan_speed;  // Fan speed percent (when not automatic)
    uint    fan_auto;   // Fan speed is automatically controlled
    uint    fan_min;    // Minimum fan speed percent
    uint    fan_rpm;    // Maximum fan RPM
    uint    temp_min;   // Temperature C for minimum fan speed
    uint    temp_max;   // Temperature C for maximum fan speed
} settings_t;

static layout_t lay;
static uint     lay_style;     // Layout style in use
static WORD     border_w;      // Window left + right border width
static WORD     border_h;      // Window top + bottom border height

static const struct TextAttr topaz8_attr = {
    (STRPTR) "topaz.font", 8, FS_NORMAL, FPF_ROMFONT
};
static struct TextAttr font_attr;  // Font in use by the window

static struct Screen   *screen;
static struct Window   *window;
static struct DrawInfo *drawinfo;
static struct TextFont *font;
static APTR             visualinfo;
static struct NewGadget ng;
static struct Menu     *menus;
static struct Gadget   *gadgets;
static struct Gadget   *gadget_name;
static struct Gadget   *gadget_fan_speed;
static struct Gadget   *gadget_fan_auto;
static struct Gadget   *gadget_fan_min;
static struct Gadget   *gadget_fan_rpm;
static struct Gadget   *gadget_temp_min;
static struct Gadget   *gadget_temp_max;
static struct Gadget   *gadget_save;
static struct Gadget   *gadget_reload;
static struct Gadget   *gadget_stop;
static struct Hook      edit_hook;

static struct MsgPort     *timer_port;
static struct timerequest *timer_req;
static uint8_t             timer_open;
static uint8_t             timer_pending;
static struct MsgPort     *instance_port;

static UWORD pen_text     = 1;
static UWORD pen_back     = 0;
static UWORD pen_fill     = 3;
static UWORD pen_filltext = 1;

static char  window_title[40];
static char  status_text[STATUS_CHARS + 1];
static char  status_saved[STATUS_CHARS + 1];  // Status before ESC warning
static char  fw_filename[256];    // Firmware file name of last operation
static int   prog_percent = -1;   // -1 when no operation has been started
static uint  prog_fill;
static uint8_t busy;              // Operation in progress
static uint8_t op_abort;          // Stop was selected
static uint8_t esc_warned;        // ESC has been pressed once
static uint8_t resize_wait;       // Intuiticks waited for a window resize
static uint8_t resize_deferred;   // Window size changed during operation
static uint8_t menu_ac_feature;   // Menu strip has AC poweron checkmark
static uint8_t menu_ac_checked;   // State of AC poweron checkmark
static int8_t  shown_enable[GID_STOP + 1];  // Gadget enable state displayed
static int8_t  shown_menu[4];     // Menu enable state displayed
static int8_t  shown_menu_save;   // Save menu item enable state displayed
static int8_t  shown_menu_power;  // Power control items enable state displayed

static int   arg_left    = -1;    // Window position from LEFT= tool type
static int   arg_top     = -1;    // Window position from TOP= tool type
static int   arg_refresh = -1;    // Refresh seconds from REFRESH= tool type

/* Information from the BEC */
static bec_id_t      id;          // BEC ID
static bcg_state_t   state;       // BEC power, USB, and keyboard state
static bec_sensors_t sensors[SENSOR_MAX];
static uint          sensor_count;
static uint64_t      uptime;      // BEC uptime in microseconds
static settings_t    edit;        // Settings as edited
static settings_t    saved;       // Settings stored in BEC
static uint8_t       online;      // BEC is answering
static uint8_t       ever_online; // BEC has answered at least once
static uint8_t       in_updater;  // BEC is running its firmware updater
static uint8_t       fan_valid;   // BEC provided fan settings
static uint8_t       fan_board = 1;  // Board has a fan (not KeyJAM)
static uint8_t       state_valid; // BEC provided state
static uint8_t       ac_feature;  // BEC reports the AC poweron setting
static uint8_t       poll_fails;  // Consecutive failed polls

/* Text which is currently displayed, so only changes are drawn */
static char shown_sensor[SENSOR_MAX][SENSOR_ROW_MAX + 2];
static char shown_uptime[ID_CHARS + 1];
static char shown_state[3][STATE_CHARS + 1];

static const char *const power_state_names[] = {
    [BGC_POWER_STATE_INITIAL]      = "Initial",
    [BGC_POWER_STATE_POWERING_ON]  = "Powering on",
    [BGC_POWER_STATE_POWERING_OFF] = "Powering off",
    [BGC_POWER_STATE_CYCLE]        = "Power cycling",
    [BGC_POWER_STATE_ON]           = "On",
    [BGC_POWER_STATE_OFF]          = "Off",
    [BGC_POWER_STATE_FAULT]        = "Fault",
    [BGC_POWER_STATE_FAULT_ON]     = "Fault: failed to power on",
    [BGC_POWER_STATE_FAULT_OFF]    = "Fault: failed to power off",
};

static void draw_status(void);
static void draw_progress(void);
static void draw_window(void);
static void update_controls(void);
static void window_resized(void);
static uint menus_create(void);


/* ------------------------------------------------------------------------
 * Text, status, and requesters
 * ------------------------------------------------------------------------ */

/*
 * text_pens
 * ---------
 * Display text at the specified position in the window using the
 * specified pens. Exactly width characters are drawn, padded with spaces,
 * so that old text is erased.
 */
static void
text_pens(WORD x, WORD y, const char *str, uint width, UWORD fg, UWORD bg)
{
    struct RastPort *rp = window->RPort;
    char buf[96];
    uint len = strlen(str);

    if (width > sizeof (buf))
        width = sizeof (buf);
    if (len > width)
        len = width;
    memset(buf, ' ', width);
    memcpy(buf, str, len);

    SetFont(rp, font);
    SetAPen(rp, fg);
    SetBPen(rp, bg);
    SetDrMd(rp, JAM2);
    Move(rp, lay.ox + x, lay.oy + y + font->tf_Baseline);
    Text(rp, (STRPTR) buf, width);
}

static void
text_at(WORD x, WORD y, const char *str, uint width)
{
    text_pens(x, y, str, width, pen_text, pen_back);
}

/*
 * bevel
 * -----
 * Draw a beveled box in the window.
 */
static void
bevel(WORD x, WORD y, WORD w, WORD h, uint recessed)
{
    DrawBevelBox(window->RPort, lay.ox + x, lay.oy + y, w, h,
                 GT_VisualInfo, (ULONG) visualinfo,
                 recessed ? GTBB_Recessed : TAG_IGNORE, TRUE,
                 TAG_DONE);
}

/*
 * Functions which take variable arguments must not be inlined: the
 * compiler otherwise builds a va_list which does not match the arguments.
 */
#define VARARGS_FUNC __attribute__((noinline))

/*
 * set_status
 * ----------
 * Update the status line text. This also cancels a pending ESC warning.
 */
static void VARARGS_FUNC
set_status(const char *fmt, ...)
{
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(status_text, sizeof (status_text), fmt, ap);
    va_end(ap);
    esc_warned = 0;
    if (window != NULL)
        draw_status();
}

/*
 * request
 * -------
 * Display a requester and wait for the user to select one of the
 * buttons. The buttons string is in EasyRequest() format, such as
 * "Yes|No". The right-most button returns 0.
 */
static LONG
request(const char *buttons, const char *text)
{
    struct EasyStruct es;
    ULONG             args[1];

    es.es_StructSize   = sizeof (es);
    es.es_Flags        = 0;
    es.es_Title        = (STRPTR) PROGRAM_NAME;
    es.es_TextFormat   = (STRPTR) "%s";
    es.es_GadgetFormat = (STRPTR) buttons;
    args[0] = (ULONG) text;

    return (EasyRequestArgs(window, &es, NULL, (APTR) args));
}

/*
 * show_error
 * ----------
 * Report a failure in the status line of the window. Line breaks in the
 * message are replaced, so that it is a single line. A requester is only
 * used if there is no window.
 */
static void VARARGS_FUNC
show_error(const char *fmt, ...)
{
    static char msgbuf[256];
    va_list     ap;
    char       *src;
    char       *dst;

    va_start(ap, fmt);
    vsnprintf(msgbuf, sizeof (msgbuf), fmt, ap);
    va_end(ap);

    if (window == NULL) {
        (void) request("OK", msgbuf);
        return;
    }
    for (src = msgbuf, dst = status_text;
         (*src != '\0') && (dst < status_text + sizeof (status_text) - 2);
         src++) {
        if (*src != '\n') {
            *(dst++) = *src;
        } else if ((dst > status_text) && (dst[-1] != ' ')) {
            if ((dst[-1] != '.') && (dst[-1] != ':'))
                *(dst++) = ':';
            *(dst++) = ' ';
        }
    }
    *dst = '\0';
    esc_warned = 0;
    draw_status();
}

/*
 * show_notice
 * -----------
 * Display a requester with information which does not fit in the status
 * line, and wait for the user to acknowledge it.
 */
static void VARARGS_FUNC
show_notice(const char *fmt, ...)
{
    static char msgbuf[512];
    va_list     ap;

    va_start(ap, fmt);
    vsnprintf(msgbuf, sizeof (msgbuf), fmt, ap);
    va_end(ap);
    (void) request("OK", msgbuf);
}

/*
 * ask
 * ---
 * Display a requester for the user to make a choice. See request().
 */
static LONG VARARGS_FUNC
ask(const char *buttons, const char *fmt, ...)
{
    static char msgbuf[512];
    va_list     ap;

    va_start(ap, fmt);
    vsnprintf(msgbuf, sizeof (msgbuf), fmt, ap);
    va_end(ap);
    return (request(buttons, msgbuf));
}

/*
 * str_to_uint
 * -----------
 * Convert a string of decimal digits to an unsigned integer. Values which
 * are too large are returned as 0xffffffff.
 */
static uint
str_to_uint(const char *str)
{
    uint value = 0;

    while (*str == ' ')
        str++;
    while ((*str >= '0') && (*str <= '9')) {
        if (value > 100000000)
            return (0xffffffff);
        value = value * 10 + *(str++) - '0';
    }
    return (value);
}

/*
 * dos_error
 * ---------
 * Returns a string describing the most recent AmigaDOS error.
 */
static const char *
dos_error(void)
{
    static char buf[82];
    LONG        err = IoErr();

    buf[0] = '\0';
    if ((err == 0) || (Fault(err, NULL, (STRPTR) buf, sizeof (buf)) == 0))
        sprintf(buf, "Error %d", (int) err);
    return (buf);
}

/*
 * interface_name
 * --------------
 * Returns the name of the message interface in use with the BEC.
 */
static const char *
interface_name(void)
{
    switch (bec_msg_interface) {
        case BEC_MSG_INTERFACE_RTC:
            return ("RTC");
        case BEC_MSG_INTERFACE_KBD:
            return ("Keyboard");
        default:
            return ("Unknown");
    }
}

/*
 * power_control
 * -------------
 * Returns non-zero if the BEC controls the power of the board which it is
 * on. Only the AmigaPCI has this. Other boards can still power cycle USB.
 */
static uint
power_control(void)
{
    return (online && !in_updater &&
            (id.bid_board_type == BOARD_TYPE_AMIGAPCI));
}

/*
 * board_type_name
 * ---------------
 * Returns the name of the board type reported by the BEC.
 */
static const char *
board_type_name(uint type)
{
    static char buf[24];

    switch (type) {
        case 0:
            return ("Unknown board");
        case 1:
            return ("AmigaPCI");
        case 2:
            return ("APCIDev");
        case 3:
            return ("KeyJAM");
        default:
            sprintf(buf, "Unknown board (%u)", type);
            return (buf);
    }
}


/* ------------------------------------------------------------------------
 * BEC information and settings
 * ------------------------------------------------------------------------ */

/*
 * sensors_load
 * ------------
 * Acquire all sensor readings from the BEC. Returns the message status,
 * which is 0 on success. sensors[] and sensor_count are only updated on
 * success.
 */
static uint
sensors_load(void)
{
    static bec_sensors_t reply[SENSORS_PER_REPLY];
    static bec_sensors_t all[SENSOR_MAX];
    uint                 start = 0;
    uint                 count;
    uint                 rlen;
    uint                 rc;

    while (start < SENSOR_MAX) {
        uint8_t req = start;

        rc = send_cmd_retry(BEC_CMD_SENSORS, &req, sizeof (req),
                            reply, sizeof (reply), &rlen);
        if (rc != 0)
            return (rc);
        count = rlen / sizeof (reply[0]);
        if (count == 0)
            break;
        if (count > SENSOR_MAX - start)
            count = SENSOR_MAX - start;
        memcpy(&all[start], reply, count * sizeof (reply[0]));
        start += count;
    }
    memcpy(sensors, all, start * sizeof (all[0]));
    sensor_count = start;
    return (0);
}

/*
 * bec_state_load
 * --------------
 * Acquire the BEC power, USB, and keyboard state. Returns the message
 * status, which is 0 on success.
 */
static uint
bec_state_load(void)
{
    bcg_state_t reply;
    uint8_t     req = BC_GET;
    uint        rlen;
    uint        rc;

    memset(&reply, 0, sizeof (reply));
    rc = send_cmd_retry(BEC_CMD_CONTROL, &req, sizeof (req),
                        &reply, sizeof (reply), &rlen);
    if ((rc == 0) && (rlen < offsetof(bcg_state_t, bcg_ac_poweron)))
        rc = BEC_STATUS_BADLEN;
    if (rc == 0) {
        state = reply;
        state_valid = 1;
    }
    return (rc);
}

/*
 * fan_load
 * --------
 * Acquire the fan settings which are stored in the BEC. Returns the
 * message status, which is 0 on success.
 */
static uint
fan_load(void)
{
    bec_fan_t          req;
    bec_fan_settings_t fs;
    uint               rlen;
    uint               rc;

    memset(&req, 0, sizeof (req));
    memset(&fs, 0, sizeof (fs));
    req.bf_fan_op = BF_GET;
    rc = send_cmd_retry(BEC_CMD_FAN, &req, sizeof (req),
                        &fs, sizeof (fs), &rlen);
    if ((rc == 0) && (rlen < offsetof(bec_fan_settings_t, bfs_unused)))
        rc = BEC_STATUS_BADLEN;
    if (rc != 0)
        return (rc);

    saved.fan_auto  = (fs.bfs_fan_speed & FAN_AUTO) ? 1 : 0;
    saved.fan_speed = fs.bfs_fan_speed & ~FAN_AUTO;
    saved.fan_min   = fs.bfs_fan_speed_min;
    saved.fan_rpm   = fs.bfs_fan_rpm_max;
    saved.temp_min  = fs.bfs_temp_min;
    saved.temp_max  = fs.bfs_temp_max;
    return (0);
}

/*
 * bec_load
 * --------
 * Acquire all information from the BEC. If probe is set, the BEC is only
 * given a single chance to identify itself, so that an absent BEC does
 * not stall the program for long. Returns the message status of the BEC
 * identify, which is 0 if the BEC is answering.
 */
static uint
bec_load(uint probe)
{
    bec_id_t new_id;
    uint     rlen;
    uint     rc;

    if (probe) {
        /* The fast interface may have become available */
        (void) bec_msg_rtc_upgrade();
        memset(&new_id, 0, sizeof (new_id));
        rc = send_cmd(BEC_CMD_ID, NULL, 0, &new_id, sizeof (new_id), &rlen);
    } else {
        rc = fw_identify(&new_id);
    }
    if (rc != 0)
        return (rc);

    id = new_id;
    id.bid_serial[sizeof (id.bid_serial) - 1] = '\0';
    id.bid_name[sizeof (id.bid_name) - 1] = '\0';
    in_updater = fw_in_updater(&id);
    ac_feature = (id.bid_features & BID_FEATURE_AC_POWERON) ? 1 : 0;
    memset(saved.name, 0, sizeof (saved.name));
    strcpy(saved.name, id.bid_name);

    fan_valid   = 0;
    state_valid = 0;
    if (!in_updater) {
        uint64_t usecs;

        /* Only the AmigaPCI and APCIDev have fan control */
        fan_board = ((id.bid_board_type == BOARD_TYPE_AMIGAPCI) ||
                     (id.bid_board_type == BOARD_TYPE_APCIDEV));
        fan_valid = fan_board && (fan_load() == 0);
        (void) bec_state_load();
        (void) sensors_load();
        if (send_cmd_retry(BEC_CMD_UPTIME, NULL, 0, &usecs, sizeof (usecs),
                           NULL) == 0) {
            uptime = usecs;
        }
    } else {
        uptime = 0;
    }
    online = 1;
    ever_online = 1;
    poll_fails = 0;
    return (0);
}

/*
 * settings_dirty
 * --------------
 * Returns non-zero if there are settings which have been changed, but
 * have not been saved to the BEC.
 */
static uint
settings_dirty(void)
{
    if (!online)
        return (0);
    if (strcmp(edit.name, saved.name) != 0)
        return (1);
    if (!fan_valid)
        return (0);
    if (edit.fan_auto != saved.fan_auto)
        return (1);
    if (!edit.fan_auto && (edit.fan_speed != saved.fan_speed))
        return (1);
    return ((edit.fan_min != saved.fan_min) ||
            (edit.fan_rpm != saved.fan_rpm) ||
            (edit.temp_min != saved.temp_min) ||
            (edit.temp_max != saved.temp_max));
}

/*
 * pull_edits
 * ----------
 * Copy the content of the gadgets to the edited settings.
 */
static void
pull_edits(void)
{
    if (gadgets == NULL)
        return;

    memset(edit.name, 0, sizeof (edit.name));
    strncpy(edit.name, SI_BUF(gadget_name), sizeof (edit.name) - 1);
    if (gadget_fan_speed == NULL)
        return;  // No fan gadgets for this board
    edit.fan_speed = str_to_uint(SI_BUF(gadget_fan_speed));
    edit.fan_auto  = (gadget_fan_auto->Flags & GFLG_SELECTED) ? 1 : 0;
    edit.fan_min   = str_to_uint(SI_BUF(gadget_fan_min));
    edit.fan_rpm   = str_to_uint(SI_BUF(gadget_fan_rpm));
    edit.temp_min  = str_to_uint(SI_BUF(gadget_temp_min));
    edit.temp_max  = str_to_uint(SI_BUF(gadget_temp_max));
}

/*
 * push_edits
 * ----------
 * Copy the edited settings to the gadgets.
 */
static void
push_edits(void)
{
    if (gadgets == NULL)
        return;

    GT_SetGadgetAttrs(gadget_name, window, NULL,
                      GTST_String, (ULONG) edit.name, TAG_DONE);
    if (gadget_fan_speed != NULL) {
        GT_SetGadgetAttrs(gadget_fan_speed, window, NULL,
                          GTIN_Number, edit.fan_speed, TAG_DONE);
        GT_SetGadgetAttrs(gadget_fan_auto, window, NULL,
                          GTCB_Checked, edit.fan_auto, TAG_DONE);
        GT_SetGadgetAttrs(gadget_fan_min, window, NULL,
                          GTIN_Number, edit.fan_min, TAG_DONE);
        GT_SetGadgetAttrs(gadget_fan_rpm, window, NULL,
                          GTIN_Number, edit.fan_rpm, TAG_DONE);
        GT_SetGadgetAttrs(gadget_temp_min, window, NULL,
                          GTIN_Number, edit.temp_min, TAG_DONE);
        GT_SetGadgetAttrs(gadget_temp_max, window, NULL,
                          GTIN_Number, edit.temp_max, TAG_DONE);
    }

    /* Gadgets which are disabled do not always redraw their content */
    memset(shown_enable, -1, sizeof (shown_enable));
}

/*
 * fan_set
 * -------
 * Send a fan setting to the BEC, which applies and stores it. Returns
 * the message status, which is 0 on success.
 */
static uint
fan_set(uint op, uint value)
{
    bec_fan_t req;

    memset(&req, 0, sizeof (req));
    req.bf_fan_op = op;
    req.bf_value  = value;
    return (send_cmd_retry(BEC_CMD_FAN, &req, sizeof (req), NULL, 0, NULL));
}

/*
 * name_set
 * --------
 * Send the board name to the BEC, which stores it. Returns the message
 * status, which is 0 on success.
 */
static uint
name_set(const char *name)
{
    char buf[5 + sizeof (edit.name)];
    uint len = strlen(name);

    memcpy(buf, "name", 5);
    memcpy(buf + 5, name, len + 1);
    return (send_cmd_retry(BEC_CMD_SET, buf, 5 + len + 1, NULL, 0, NULL));
}

/*
 * settings_save
 * -------------
 * Send settings which have been changed to the BEC, and then acquire
 * the settings from the BEC again.
 */
static void
settings_save(void)
{
    const char *what = NULL;
    uint        rc = 0;

    pull_edits();
    if (!online || !settings_dirty())
        return;

    if (fan_valid) {
        if (!edit.fan_auto && (edit.fan_speed > 100))
            what = "Fan speed must be 0 to 100 percent.";
        else if (edit.fan_min > 100)
            what = "Minimum fan speed must be 0 to 100 percent.";
        else if (edit.fan_rpm > 0xffff)
            what = "Maximum fan RPM must be 0 to 65535.";
        else if ((edit.temp_min > 0xff) || (edit.temp_max > 0xff))
            what = "Fan temperatures must be 0 to 255 C.";
        else if (edit.temp_min >= edit.temp_max)
            what = "Fan Min temp must be below Max temp.";
        if (what != NULL) {
            show_error("%s", what);
            return;
        }
    }

    if (strcmp(edit.name, saved.name) != 0) {
        what = "board name";
        rc = name_set(edit.name);
    }
    if ((rc == 0) && fan_valid) {
        if (edit.fan_auto != saved.fan_auto ||
            (!edit.fan_auto && (edit.fan_speed != saved.fan_speed))) {
            what = "fan speed";
            if (edit.fan_auto)
                rc = fan_set(BF_SET_SPEED_AUTO, 0);
            else
                rc = fan_set(BF_SET_SPEED_SET, edit.fan_speed);
        }
        if ((rc == 0) && (edit.fan_min != saved.fan_min)) {
            what = "minimum fan speed";
            rc = fan_set(BF_SET_SPEED_MIN, edit.fan_min);
        }
        if ((rc == 0) && (edit.fan_rpm != saved.fan_rpm)) {
            what = "maximum fan RPM";
            rc = fan_set(BF_SET_RPM_MAX, edit.fan_rpm);
        }
        if ((rc == 0) && (edit.temp_min != saved.temp_min)) {
            what = "fan minimum temperature";
            rc = fan_set(BF_SET_TEMP_MIN, edit.temp_min);
        }
        if ((rc == 0) && (edit.temp_max != saved.temp_max)) {
            what = "fan maximum temperature";
            rc = fan_set(BF_SET_TEMP_MAX, edit.temp_max);
        }
    }

    /* Find out what the BEC now has stored */
    if (bec_load(0) != 0) {
        online = 0;
        set_status("No BEC response");
    } else if (rc == 0) {
        edit = saved;
        push_edits();
        set_status("Settings saved to BEC");
    } else {
        set_status("Save to BEC failed");
    }
    draw_window();
    update_controls();
    if (rc != 0)
        show_error("Failed to set %s: %s", what, bec_err(rc));
}


/* ------------------------------------------------------------------------
 * Window display
 * ------------------------------------------------------------------------ */

/*
 * layout_compute
 * --------------
 * Compute positions of everything in the window from the size of the
 * font which is in use, the layout style, and the number of sensors.
 */
static void
layout_compute(uint style, uint monitor)
{
    WORD fw  = font->tf_XSize;
    WORD fh  = font->tf_YSize;
    WORD gap = (style == 0) ? 3 : 1;
    WORD y;
    uint count = ever_online ? sensor_count : SENSOR_DEFAULT;

    lay.fw          = fw;
    lay.fh          = fh;
    lay.gh          = fh + 4;
    lay.width       = WIN_CHARS * fw;
    lay.margin      = fw;
    lay.colb_x      = lay.margin + (ID_CHARS + 1) * fw;
    lay.monitor     = monitor;
    lay.sens_cols   = (style == 2) ? 2 : 1;
    lay.sens_limits = (style == 2) ? 0 : 1;
    lay.sens_rows   = (count + lay.sens_cols - 1) / lay.sens_cols;
    if (lay.sens_rows == 0)
        lay.sens_rows = 1;

    /*
     * The ID block is four rows of text. The board name gadget is in the
     * fourth row. The monitor only has a single row.
     */
    lay.id_y     = 2;
    lay.id_row_h = fh + ((style == 0) ? 2 : 1);
    if (monitor)
        y = lay.id_y + fh + 1;
    else
        y = lay.id_y + 3 * lay.id_row_h + lay.gh;

    lay.sens_x      = lay.margin;
    lay.sens_y      = y + gap;
    lay.sens_w      = lay.width - 2 * lay.margin;
    lay.sens_row_h  = fh + ((style == 1) ? 0 : 1);
    lay.sens_rows_y = lay.sens_y + fh + 5;
    lay.sens_h      = fh + 5 + lay.sens_rows * lay.sens_row_h + 3;
    lay.sens_text_x = lay.sens_x + ((lay.sens_cols > 1) ? (fw / 2) : fw);
    y = lay.sens_y + lay.sens_h;

    if (monitor) {
        /* No status line: the uptime row reports what is necessary */
        lay.stat_y  = y;
        lay.inner_h = y + gap + 1;
        return;
    }

    lay.fan      = fan_board;
    lay.fan_y[0] = y + gap + 1;
    lay.fan_y[1] = lay.fan_y[0] + lay.gh + ((style == 0) ? 2 : 1);
    if (lay.fan)
        lay.stat_y = lay.fan_y[1] + lay.gh + gap + 1;
    else
        lay.stat_y = y + gap;  // No fan gadget rows
    lay.btn_y    = lay.stat_y + fh + 2 + gap + 1;
    lay.inner_h  = lay.btn_y + lay.gh + 2;

    /* The progress bar is between the Reload and Stop buttons */
    lay.prog_h   = fh + 2;
    lay.prog_y   = lay.btn_y + 1;
    lay.prog_x   = lay.margin + BUTTON_W(4) + 4 + BUTTON_W(6) + 2 * fw;
    lay.prog_w   = lay.width - lay.margin - BUTTON_W(4) - 6 * fw - lay.prog_x;
}

/*
 * draw_status
 * -----------
 * Display the status line.
 */
static void
draw_status(void)
{
    if (lay.monitor)
        return;  // The monitor window has no status line
    text_at(lay.margin, lay.stat_y + 1, status_text, STATUS_CHARS);
}

/*
 * draw_progress
 * -------------
 * Display the interior of the progress bar and the percent complete.
 */
static void
draw_progress(void)
{
    struct RastPort *rp = window->RPort;
    char buf[8];
    WORD x  = lay.ox + lay.prog_x + 2;
    WORD y  = lay.oy + lay.prog_y + 1;
    WORD w  = lay.prog_w - 4;
    WORD y2 = y + lay.prog_h - 3;

    if (lay.monitor)
        return;

    if (prog_fill > 0) {
        SetAPen(rp, pen_fill);
        RectFill(rp, x, y, x + prog_fill - 1, y2);
    }
    if (prog_fill < (uint) w) {
        SetAPen(rp, pen_back);
        RectFill(rp, x + prog_fill, y, x + w - 1, y2);
    }

    buf[0] = '\0';
    if (prog_percent >= 0)
        sprintf(buf, "%3d%%", prog_percent);
    text_at(lay.prog_x + lay.prog_w + 4, lay.prog_y + 1, buf, 4);
}

/*
 * draw_id
 * -------
 * Display BEC identification information (version, build, board, serial).
 */
static void
draw_id(void)
{
    char buf[80];
    WORD y = lay.id_y + 1;

    if (lay.monitor)
        return;

    if (id.bid_date[0] == 0) {
        strcpy(buf, "BEC");  // Have not heard from the BEC yet
    } else {
        snprintf(buf, sizeof (buf),
                 "BEC %u.%u  Built %02u%02u-%02u-%02u %02u:%02u:%02u",
                 id.bid_version[0], id.bid_version[1],
                 id.bid_date[0], id.bid_date[1],
                 id.bid_date[2], id.bid_date[3],
                 id.bid_time[0], id.bid_time[1], id.bid_time[2]);
    }
    text_at(lay.margin, y, buf, ID_CHARS);

    buf[0] = '\0';
    if (id.bid_date[0] != 0) {
        if (in_updater)
            strcpy(buf, "Firmware updater is running");
        else
            snprintf(buf, sizeof (buf), "%s Rev %u",
                     board_type_name(id.bid_board_type), id.bid_board_rev);
    }
    text_at(lay.margin, y + lay.id_row_h, buf, ID_CHARS);

    buf[0] = '\0';
    if ((id.bid_date[0] != 0) && !in_updater)
        snprintf(buf, sizeof (buf), "Serial %s", id.bid_serial);
    text_at(lay.margin, y + 2 * lay.id_row_h, buf, ID_CHARS);
}

/*
 * draw_uptime
 * -----------
 * Display the BEC uptime, if it has changed.
 */
static void
draw_uptime(void)
{
    char buf[80];
    uint secs = uptime / 1000000;
    uint len;

    if (lay.monitor && esc_warned) {
        strcpy(buf, "Press ESC again to exit");
    } else if (lay.monitor && !online) {
        strcpy(buf, "No BEC response");
    } else if (!online || in_updater || (uptime == 0)) {
        strcpy(buf, "Uptime -");
    } else {
        len = snprintf(buf, sizeof (buf), "Uptime %ud %02u:%02u:%02u",
                       secs / 86400, (secs / 3600) % 24, (secs / 60) % 60,
                       secs % 60);
        snprintf(buf + len, sizeof (buf) - len, " (%u sec)", secs);
        if (strlen(buf) > ID_CHARS)
            buf[len] = '\0';  // Seconds do not fit
    }
    if (strncmp(buf, shown_uptime, ID_CHARS) == 0)
        return;
    strncpy(shown_uptime, buf, ID_CHARS);
    text_at(lay.margin, lay.id_y + 1 + (lay.monitor ? 0 : 3 * lay.id_row_h),
            buf, ID_CHARS);
}

/*
 * draw_state
 * ----------
 * Display the BEC power state, USB device counts, and the message
 * interface, where they have changed.
 */
static void
draw_state(void)
{
    char buf[3][80];
    uint row;
    uint cur = 0;

    if (lay.monitor)
        return;  // The monitor window only has the uptime and sensors

    /* Power state is only shown for a board where the BEC controls power */
    buf[2][0] = '\0';
    if (online && state_valid) {
        if (!power_control())
            ;
        else if (state.bcg_power_state < ARRAY_SIZE(power_state_names))
            snprintf(buf[cur++], sizeof (buf[0]), "Power  %s",
                     power_state_names[state.bcg_power_state]);
        else
            snprintf(buf[cur++], sizeof (buf[0]), "Power  Unknown (%u)",
                     state.bcg_power_state);
        snprintf(buf[cur++], sizeof (buf[0]),
                 "USB    Kbd %u  Mouse %u  Joy %u",
                 state.bcg_usb_keyboards, state.bcg_usb_mice,
                 state.bcg_usb_joysticks);
    } else {
        if (!online || power_control())
            strcpy(buf[cur++], "Power  -");
        strcpy(buf[cur++], "USB    -");
    }
    snprintf(buf[cur], sizeof (buf[0]), "Link   %s",
             online ? interface_name() : "No BEC response");

    for (row = 0; row < 3; row++) {
        if (strncmp(buf[row], shown_state[row], STATE_CHARS) == 0)
            continue;
        strncpy(shown_state[row], buf[row], STATE_CHARS);
        text_at(lay.colb_x, lay.id_y + 1 + row * lay.id_row_h, buf[row],
                STATE_CHARS);
    }
}

/*
 * sensor_suffix
 * -------------
 * Converts a BEC sensor type to the units suffix to display.
 */
static const char *
sensor_suffix(uint type)
{
    switch (type) {
        case 'C':
            return ("C");
        case 'R':
            return ("RPM");
        case '%':
            return ("%");
        default:
            return ("V");
    }
}

/*
 * sensor_limit_text
 * -----------------
 * Format a sensor limit, which is in milli-units, as 9 characters.
 */
static void
sensor_limit_text(char *buf, int value, const char *suffix)
{
    int units = value / 1000;

    if (*suffix == 'C') {
        uint tenths = (abs(value) % 1000) / 100;
        sprintf(buf, "%3d.%u %-3s", units, tenths, suffix);
    } else if ((*suffix == 'R') || (*suffix == '%')) {
        sprintf(buf, "%5d %-3s", units, suffix);  // RPM or %
    } else {
        uint hundredths = (abs(value) % 1000) / 10;
        if ((units < -9) || (units > 9))
            sprintf(buf, "%3d.%u %-3s", units, hundredths / 10, suffix);
        else if ((value < 0) && (units == 0))
            sprintf(buf, "-0.%02u %-3s", hundredths, suffix);
        else
            sprintf(buf, "%2d.%02u %-3s", units, hundredths, suffix);
    }
}

/*
 * sensor_reading_text
 * -------------------
 * Format a sensor reading, which is in milli-units, with rounding.
 */
static void
sensor_reading_text(char *buf, int value, const char *suffix)
{
    uint units;

    if (*suffix == 'C') {
        uint tenths;
        value += (value >= 0) ? 50 : -50;
        units = abs(value) / 1000;
        tenths = (abs(value) % 1000) / 100;
        sprintf(buf, "%s%u.%u %-3s",
                (value < 0) ? "-" : "", units, tenths, suffix);
    } else if ((*suffix == 'R') || (*suffix == '%')) {
        value += (value >= 0) ? 500 : -500;
        sprintf(buf, "%d %-3s", value / 1000, suffix);  // RPM or %
    } else {
        uint hundredths;
        value += (value >= 0) ? 5 : -5;
        units = abs(value) / 1000;
        hundredths = (abs(value) % 1000) / 10;
        sprintf(buf, "%s%u.%02u %-3s",
                (value < 0) ? "-" : "", units, hundredths, suffix);
    }
}

/*
 * draw_sensor
 * -----------
 * Display a sensor's name, reading, status, and (if there is space in
 * the layout) limits, if any of them have changed. The status of a
 * sensor which is outside its limits is highlighted.
 */
static void
draw_sensor(uint num)
{
    bec_sensors_t *bs = &sensors[num];
    const char    *suffix = sensor_suffix(bs->bs_type);
    const char    *status = "";
    char           reading[24];
    char           lo[24];
    char           hi[24];
    char           buf[SENSOR_ROW_MAX + 32];
    uint           chars = SENSOR_COL_CHARS;
    uint           alarm = 0;
    WORD           x;
    WORD           y;

    if (online && !in_updater) {
        sensor_reading_text(reading, bs->bs_reading, suffix);
        if (bs->bs_state & BS_STATE_IGNORED) {
            status = "Ignored";
        } else if (bs->bs_state & BS_STATE_UNDER_LIMIT) {
            status = "Under limit";
            alarm = 1;
        } else if (bs->bs_state & BS_STATE_OVER_LIMIT) {
            status = "Over limit";
            alarm = 1;
        } else {
            status = "Normal";
        }
    } else {
        strcpy(reading, "-");
    }
    snprintf(buf, sizeof (buf), "%-*.*s %*s %-*s",
             SENSOR_NAME_CHARS, SENSOR_NAME_CHARS, bs->bs_name,
             SENSOR_READ_CHARS, reading, SENSOR_STATUS_CHARS, status);
    if (lay.sens_limits) {
        sensor_limit_text(lo, bs->bs_warn_lo, suffix);
        sensor_limit_text(hi, bs->bs_warn_hi, suffix);
        snprintf(buf + SENSOR_COL_CHARS, sizeof (buf) - SENSOR_COL_CHARS,
                 " [ %.9s - %.9s ]", lo, hi);
        chars = SENSOR_ROW_MAX;
    }
    buf[chars] = alarm ? '!' : ' ';  // Highlight is part of what is shown
    buf[chars + 1] = '\0';
    if (strcmp(buf, shown_sensor[num]) == 0)
        return;
    strcpy(shown_sensor[num], buf);

    x = lay.sens_text_x + (num % lay.sens_cols) * SENSOR_COL_PITCH * lay.fw;
    y = lay.sens_rows_y + (num / lay.sens_cols) * lay.sens_row_h;
    text_at(x, y, buf, SENSOR_SEG1_CHARS);
    x += SENSOR_SEG1_CHARS * lay.fw;
    text_pens(x, y, buf + SENSOR_SEG1_CHARS, SENSOR_STATUS_CHARS,
              alarm ? pen_filltext : pen_text, alarm ? pen_fill : pen_back);
    if (lay.sens_limits) {
        x += SENSOR_STATUS_CHARS * lay.fw;
        text_at(x, y, buf + SENSOR_COL_CHARS, 1 + SENSOR_LIMIT_CHARS);
    }
}

/*
 * draw_sensors
 * ------------
 * Display all sensors which have changed.
 */
static void
draw_sensors(void)
{
    uint num;
    uint max = lay.sens_rows * lay.sens_cols;

    for (num = 0; (num < sensor_count) && (num < max); num++)
        draw_sensor(num);
}

/*
 * draw_sensor_frame
 * -----------------
 * Display the frame and column titles of the sensor table.
 */
static void
draw_sensor_frame(void)
{
    char buf[SENSOR_ROW_MAX + 2];
    uint col;

    bevel(lay.sens_x, lay.sens_y, lay.sens_w, lay.sens_h, 1);

    snprintf(buf, sizeof (buf), "%-*s %*s %-*s%s",
             SENSOR_NAME_CHARS, "Sensor", SENSOR_READ_CHARS, "Reading",
             SENSOR_STATUS_CHARS, "Status",
             lay.sens_limits ? "         Limits" : "");
    for (col = 0; col < lay.sens_cols; col++) {
        text_at(lay.sens_text_x + col * SENSOR_COL_PITCH * lay.fw,
                lay.sens_y + 3, buf, strlen(buf));
    }
    if (sensor_count == 0) {
        text_at(lay.sens_text_x, lay.sens_rows_y,
                ever_online ? "BEC reported no sensors" : "", 30);
    }
}

/*
 * draw_window
 * -----------
 * Display everything in the window which is not a gadget.
 */
static void
draw_window(void)
{
    /* All text must be drawn again */
    memset(shown_sensor, 0, sizeof (shown_sensor));
    memset(shown_uptime, 0, sizeof (shown_uptime));
    memset(shown_state, 0, sizeof (shown_state));

    draw_id();
    draw_uptime();
    draw_state();
    draw_sensor_frame();
    draw_sensors();
    if (!lay.monitor) {
        bevel(lay.prog_x, lay.prog_y, lay.prog_w, lay.prog_h, 1);
        draw_progress();
    }
    draw_status();
}

/*
 * window_clear
 * ------------
 * Erase the interior of the window.
 */
static void
window_clear(void)
{
    struct RastPort *rp = window->RPort;

    if ((window->Width <= window->BorderLeft + window->BorderRight) ||
        (window->Height <= window->BorderTop + window->BorderBottom)) {
        return;
    }
    SetAPen(rp, pen_back);
    SetDrMd(rp, JAM2);
    RectFill(rp, window->BorderLeft, window->BorderTop,
             window->Width - window->BorderRight - 1,
             window->Height - window->BorderBottom - 1);
}


/* ------------------------------------------------------------------------
 * Gadgets
 * ------------------------------------------------------------------------ */

/*
 * edit_hook_func
 * --------------
 * String gadget edit hook. Intuition has already done the default editing
 * when this is called. ESC ends editing of the gadget and reports ESC_CODE
 * as the Code of the IDCMP_GADGETUP message, so that pressing ESC twice
 * to exit works while a string or integer gadget is active.
 *
 * This runs on the input.device task: it must only touch the SGWork.
 */
static ULONG
edit_hook_func(struct Hook *hook __asm("a0"),
               struct SGWork *sgw __asm("a2"),
               ULONG *msg __asm("a1"))
{
    (void) hook;
    if (*msg != SGH_KEY)
        return (0);  // Command not supported

    if ((sgw->IEvent != NULL) &&
        (sgw->IEvent->ie_Class == IECLASS_RAWKEY) &&
        (sgw->IEvent->ie_Code == RAWKEY_ESC)) {
        sgw->Actions |= SGA_END;
        sgw->Actions &= ~SGA_BEEP;
        sgw->Code = ESC_CODE;
    }
    return (1);
}

/*
 * ng_set
 * ------
 * Fill in the NewGadget structure for the next gadget to create.
 */
static void
ng_set(WORD x, WORD y, WORD w, WORD h, const char *text, UWORD gid,
       ULONG flags)
{
    ng.ng_LeftEdge   = lay.ox + x;
    ng.ng_TopEdge    = lay.oy + y;
    ng.ng_Width      = w;
    ng.ng_Height     = h;
    ng.ng_GadgetText = (UBYTE *) text;
    ng.ng_TextAttr   = &font_attr;
    ng.ng_GadgetID   = gid;
    ng.ng_Flags      = flags;
    ng.ng_VisualInfo = visualinfo;
    ng.ng_UserData   = NULL;
}

/*
 * integer_create
 * --------------
 * Create an integer gadget for a fan setting.
 */
static struct Gadget *
integer_create(struct Gadget *gad, WORD x, WORD y, uint chars,
               const char *text, UWORD gid, uint value)
{
    ng_set(x, y, INTEGER_W(chars), lay.gh, text, gid, PLACETEXT_LEFT);
    return (CreateGadget(INTEGER_KIND, gad, &ng,
                         GTIN_MaxChars, chars,
                         GTIN_Number, value,
                         GTIN_EditHook, (ULONG) &edit_hook,
                         GT_Underscore, '_',
                         GA_TabCycle, TRUE,
                         TAG_DONE));
}

/*
 * gadgets_create
 * --------------
 * Create all gadgets and add them to the window. The monitor window has
 * no gadgets. Returns non-zero on failure.
 */
static uint
gadgets_create(void)
{
    struct Gadget *gad;
    WORD           fw = lay.fw;
    WORD           gh = lay.gh;
    WORD           cola = lay.margin + 16 * fw;
    WORD           colb = lay.margin + 37 * fw;
    WORD           colc = lay.margin + 60 * fw;
    WORD           x;
    WORD           w;

    if (lay.monitor) {
        update_controls();
        return (0);
    }

    edit_hook.h_Entry = (ULONG (*)()) (void (*)(void)) edit_hook_func;
    memset(shown_enable, -1, sizeof (shown_enable));

    gad = CreateContext(&gadgets);

    /* Board name, to the right of the BEC uptime */
    ng_set(lay.colb_x + 4 * fw + 8, lay.id_y + 3 * lay.id_row_h - 1,
           16 * fw + 14, gh, "_Name", GID_NAME, PLACETEXT_LEFT);
    gad = CreateGadget(STRING_KIND, gad, &ng,
                       GTST_MaxChars, sizeof (edit.name) - 1,
                       GTST_String, (ULONG) edit.name,
                       GTST_EditHook, (ULONG) &edit_hook,
                       GT_Underscore, '_',
                       GA_TabCycle, TRUE,
                       TAG_DONE);
    gadget_name = gad;

    gadget_fan_speed = NULL;
    gadget_fan_auto  = NULL;
    gadget_fan_min   = NULL;
    gadget_fan_rpm   = NULL;
    gadget_temp_min  = NULL;
    gadget_temp_max  = NULL;
    if (lay.fan) {
        /*
         * Fan settings
         *     Fan speed %      Max RPM       Min temp C
         *     Auto fan speed   Min speed %   Max temp C
         */
        gad = integer_create(gad, cola, lay.fan_y[0], 3, "_Fan speed %",
                             GID_FAN_SPEED, edit.fan_speed);
        gadget_fan_speed = gad;

        ng_set(cola, lay.fan_y[1], (26 * fw) / 8, lay.fh + 3, "_Auto fan speed",
               GID_FAN_AUTO, PLACETEXT_LEFT);
        gad = CreateGadget(CHECKBOX_KIND, gad, &ng,
                           GTCB_Checked, edit.fan_auto,
                           GTCB_Scaled, TRUE,
                           GT_Underscore, '_',
                           TAG_DONE);
        gadget_fan_auto = gad;

        gad = integer_create(gad, colb, lay.fan_y[0], 5, "Max RP_M",
                             GID_FAN_RPM, edit.fan_rpm);
        gadget_fan_rpm = gad;

        gad = integer_create(gad, colb, lay.fan_y[1], 3, "M_in speed %",
                             GID_FAN_MIN, edit.fan_min);
        gadget_fan_min = gad;

        gad = integer_create(gad, colc, lay.fan_y[0], 3, "Min _temp C",
                             GID_TEMP_MIN, edit.temp_min);
        gadget_temp_min = gad;

        gad = integer_create(gad, colc, lay.fan_y[1], 3, "Ma_x temp C",
                             GID_TEMP_MAX, edit.temp_max);
        gadget_temp_max = gad;
    }

    /* Buttons */
    x = lay.margin;
    w = BUTTON_W(4);
    ng_set(x, lay.btn_y, w, gh, "_Save", GID_SAVE, PLACETEXT_IN);
    gad = CreateGadget(BUTTON_KIND, gad, &ng,
                       GT_Underscore, '_',
                       GA_Disabled, TRUE,
                       TAG_DONE);
    gadget_save = gad;

    x += w + 4;
    w = BUTTON_W(6);
    ng_set(x, lay.btn_y, w, gh, "_Reload", GID_RELOAD, PLACETEXT_IN);
    gad = CreateGadget(BUTTON_KIND, gad, &ng,
                       GT_Underscore, '_',
                       TAG_DONE);
    gadget_reload = gad;

    w = BUTTON_W(4);
    ng_set(lay.width - lay.margin - w, lay.btn_y, w, gh, "Stop", GID_STOP,
           PLACETEXT_IN);
    gad = CreateGadget(BUTTON_KIND, gad, &ng,
                       GA_Disabled, TRUE,
                       TAG_DONE);
    gadget_stop = gad;

    if (gad == NULL) {
        FreeGadgets(gadgets);
        gadgets = NULL;
        return (1);
    }

    AddGList(window, gadgets, (UWORD) -1, -1, NULL);
    RefreshGList(gadgets, window, NULL, -1);
    GT_RefreshWindow(window, NULL);
    update_controls();
    return (0);
}

/*
 * gadgets_free
 * ------------
 * Remove all gadgets from the window and free them. Their content is
 * retained in the edited settings.
 */
static void
gadgets_free(void)
{
    if (gadgets != NULL) {
        pull_edits();
        RemoveGList(window, gadgets, -1);
        FreeGadgets(gadgets);
        gadgets = NULL;
        gadget_name      = NULL;
        gadget_fan_speed = NULL;
        gadget_fan_auto  = NULL;
        gadget_fan_min   = NULL;
        gadget_fan_rpm   = NULL;
        gadget_temp_min  = NULL;
        gadget_temp_max  = NULL;
    }
}

/*
 * gadget_enable
 * -------------
 * Enable or disable a gadget, if that is a change from what is displayed.
 */
static void
gadget_enable(struct Gadget *gad, uint enable)
{
    uint gid;

    if (gad == NULL)
        return;  // Not present in this layout
    gid = gad->GadgetID;

    if (shown_enable[gid] == (int8_t) enable)
        return;
    shown_enable[gid] = enable;
    GT_SetGadgetAttrs(gad, window, NULL,
                      GA_Disabled, enable ? FALSE : TRUE, TAG_DONE);
}

/*
 * menu_enable
 * -----------
 * Enable or disable a menu or menu item.
 */
static void
menu_enable(UWORD menunum, uint enable)
{
    if (enable)
        OnMenu(window, menunum);
    else
        OffMenu(window, menunum);
}

/*
 * ac_menu_check
 * -------------
 * Set the state of the AC poweron menu item checkmark.
 */
static void
ac_menu_check(uint checked)
{
    struct MenuItem *item;

    if ((menus == NULL) || !menu_ac_feature || (menu_ac_checked == checked))
        return;
    item = ItemAddress(menus, MENUNUM_AC);
    if (item == NULL)
        return;

    if (!busy)
        ClearMenuStrip(window);
    if (checked)
        item->Flags |= CHECKED;
    else
        item->Flags &= ~CHECKED;
    if (!busy)
        ResetMenuStrip(window, menus);
    menu_ac_checked = checked;
}

/*
 * update_controls
 * ---------------
 * Enable or disable gadgets and menu items according to the state of the
 * BEC and the settings which have been edited.
 */
static void
update_controls(void)
{
    uint dirty   = settings_dirty();
    uint ready   = online && !busy;
    uint fan     = ready && fan_valid;
    uint running = ready && !in_updater;
    uint menu;

    if (gadgets != NULL) {
        gadget_enable(gadget_name, running);
        gadget_enable(gadget_fan_speed, fan && !edit.fan_auto);
        gadget_enable(gadget_fan_auto, fan);
        gadget_enable(gadget_fan_min, fan);
        gadget_enable(gadget_fan_rpm, fan);
        gadget_enable(gadget_temp_min, fan);
        gadget_enable(gadget_temp_max, fan);
        gadget_enable(gadget_save, ready && dirty);
        gadget_enable(gadget_reload, !busy);
        gadget_enable(gadget_stop, busy == 1);
    }

    if ((menus == NULL) || busy)
        return;  // The menu strip is not attached during an operation

    if (shown_menu_save != (int8_t) (ready && dirty)) {
        shown_menu_save = ready && dirty;
        menu_enable(MENUNUM_SAVE, shown_menu_save);
    }
    for (menu = MENUNUM_FIRMWARE; menu <= MENUNUM_RESET; menu++) {
        uint enable = (menu == MENUNUM_FIRMWARE) ? ready : running;

        if (shown_menu[menu] != (int8_t) enable) {
            shown_menu[menu] = enable;
            menu_enable(FULLMENUNUM(menu, NOITEM, NOSUB), enable);
        }
    }
    if (shown_menu_power != (int8_t) power_control()) {
        uint item;

        shown_menu_power = power_control();
        for (item = 0; item < 6; item++) {
            if ((item == 2) || (item == 3))
                continue;  // USB Power Cycle and the separator bar
            if ((item == 5) && menu_ac_feature)
                continue;  // No second AC poweron item
            menu_enable(FULLMENUNUM(MENUNUM_POWER, item, NOSUB),
                        shown_menu_power);
        }
    }
    if (online && state_valid && ac_feature && power_control())
        ac_menu_check(state.bcg_ac_poweron ? 1 : 0);
}

/*
 * window_rebuild
 * --------------
 * Erase the window, then display everything and create the gadgets for
 * the layout which is in use.
 */
static void
window_rebuild(void)
{
    gadgets_free();
    window_clear();
    RefreshWindowFrame(window);
    draw_window();
    if (gadgets_create())
        show_error("Failed to create gadgets");
}

/*
 * window_resized
 * --------------
 * Handle a change of the window size, or of what the window size needs to
 * be. The window is zoomed by the user to switch between the normal
 * window and the (smaller) monitor window, which shows only the uptime
 * and sensors. The window is also resized when the number of sensors
 * reported by the BEC changes.
 */
static void
window_resized(void)
{
    uint monitor = (window->Flags & WFLG_ZOOMED) ? 1 : 0;
    WORD want_w;
    WORD want_h;

    if (busy) {
        resize_deferred = 1;  // Not while an operation is using the window
        return;
    }
    resize_deferred = 0;

    gadgets_free();
    layout_compute(lay_style, monitor);
    want_w = lay.width + border_w;
    want_h = lay.inner_h + border_h;

    if (((window->Width != want_w) || (window->Height != want_h)) &&
        (resize_wait == 0)) {
        WORD left = window->LeftEdge;
        WORD top  = window->TopEdge;

        if (left + want_w > screen->Width)
            left = (screen->Width > want_w) ? (screen->Width - want_w) : 0;
        if (top + want_h > screen->Height)
            top = (screen->Height > want_h) ? (screen->Height - want_h) : 0;

        /* IDCMP_NEWSIZE follows, and this function is then called again */
        window_clear();
        resize_wait = 1;
        ChangeWindowBox(window, left, top, want_w, want_h);
        return;
    }
    resize_wait = 0;
    window_rebuild();
}


/* ------------------------------------------------------------------------
 * Refresh timer and BEC polling
 * ------------------------------------------------------------------------ */

/*
 * refresh_seconds
 * ---------------
 * Returns the interval at which the BEC should be polled, or 0 if it
 * is not to be polled.
 */
static uint
refresh_seconds(void)
{
    if (arg_refresh >= 0)
        return (arg_refresh);
    if (bec_msg_interface == BEC_MSG_INTERFACE_RTC)
        return (REFRESH_RTC);
    return (REFRESH_KBD);
}

/*
 * timer_start
 * -----------
 * Start the timer which causes the next poll of the BEC.
 */
static void
timer_start(void)
{
    uint secs = refresh_seconds();

    if (!timer_open || timer_pending)
        return;
    if ((secs == 0) || (!online && (secs < REFRESH_KBD)))
        secs = REFRESH_KBD;  // Still notice when the BEC stops or starts

    timer_req->tr_node.io_Command = TR_ADDREQUEST;
    timer_req->tr_time.tv_secs    = secs;
    timer_req->tr_time.tv_micro   = 0;
    SendIO((struct IORequest *) timer_req);
    timer_pending = 1;
}

static void
timer_close(void)
{
    if (timer_open) {
        if (timer_pending) {
            AbortIO((struct IORequest *) timer_req);
            WaitIO((struct IORequest *) timer_req);
            timer_pending = 0;
        }
        CloseDevice((struct IORequest *) timer_req);
        timer_open = 0;
    }
    if (timer_req != NULL)
        DeleteIORequest((struct IORequest *) timer_req);
    if (timer_port != NULL)
        DeleteMsgPort(timer_port);
    timer_req  = NULL;
    timer_port = NULL;
}

/*
 * timer_setup
 * -----------
 * Open timer.device for the refresh timer. Returns non-zero on failure.
 */
static uint
timer_setup(void)
{
    timer_port = CreateMsgPort();
    if (timer_port == NULL)
        return (1);
    timer_req = (struct timerequest *)
                CreateIORequest(timer_port, sizeof (*timer_req));
    if (timer_req == NULL)
        return (1);
    if (OpenDevice((STRPTR) TIMERNAME, UNIT_VBLANK,
                   (struct IORequest *) timer_req, 0) != 0) {
        return (1);
    }
    timer_open = 1;
    return (0);
}

/*
 * bec_arrived
 * -----------
 * Display everything following first contact with the BEC, or its return
 * after it stopped answering (for example, after a BEC reset or firmware
 * update). Settings which have been edited, but not saved, are kept.
 */
static void
bec_arrived(uint was_dirty)
{
    WORD height = lay.inner_h;

    if (!was_dirty) {
        edit = saved;
        push_edits();
    }
    if (in_updater)
        set_status("BEC firmware updater is running");
    else
        set_status("BEC %u.%u is answering", id.bid_version[0],
                   id.bid_version[1]);

    if (menu_ac_feature != ac_feature)
        (void) menus_create();

    layout_compute(lay_style, lay.monitor);
    if (lay.inner_h != height) {
        window_resized();  // Sensor count or fan presence changed
    } else {
        draw_window();
        update_controls();
    }
}

/*
 * bec_lost
 * --------
 * The BEC has stopped answering.
 */
static void
bec_lost(void)
{
    online = 0;
    set_status("No BEC response");
    draw_window();
    update_controls();
}

/*
 * bec_reload
 * ----------
 * Acquire everything from the BEC again and display it. If discard is
 * set, settings which have been edited are replaced by those of the BEC.
 */
static void
bec_reload(uint discard)
{
    uint was_dirty;

    pull_edits();
    was_dirty = discard ? 0 : settings_dirty();
    if (bec_load(0) != 0)
        bec_lost();
    else
        bec_arrived(was_dirty);
}

/*
 * bec_poll
 * --------
 * Called at the refresh interval to update the uptime, state, and sensor
 * readings from the BEC. If the BEC is not answering, an attempt is made
 * to contact it.
 */
static void
bec_poll(void)
{
    uint64_t usecs;
    uint     count = sensor_count;
    uint     rc;

    if (busy)
        return;

    if (!online || in_updater) {
        uint was_updater = in_updater;
        uint was_online  = online;
        uint was_dirty;

        pull_edits();
        was_dirty = settings_dirty();
        if (bec_load(1) == 0) {
            if (!was_online || (was_updater != in_updater))
                bec_arrived(was_dirty);
        } else if (was_online) {
            bec_lost();
        }
        return;
    }
    if (refresh_seconds() == 0)
        return;

    rc = send_cmd(BEC_CMD_UPTIME, NULL, 0, &usecs, sizeof (usecs), NULL);
    if (rc != 0) {
        if (++poll_fails >= OFFLINE_POLLS)
            bec_lost();
        return;
    }
    poll_fails = 0;
    if (usecs < uptime) {
        bec_reload(0);  // BEC has restarted
        return;
    }
    uptime = usecs;
    (void) bec_state_load();
    (void) sensors_load();

    if (sensor_count != count) {
        window_resized();
        return;
    }
    draw_uptime();
    draw_state();
    draw_sensors();
    update_controls();
}


/* ------------------------------------------------------------------------
 * Operation progress
 * ------------------------------------------------------------------------ */

/*
 * progress_update
 * ---------------
 * Update the progress bar and percent complete.
 */
static void
progress_update(uint done, uint total)
{
    uint inner_w = lay.prog_w - 4;
    uint fill;
    int  percent;

    /* Scale values so that multiplication can not overflow */
    while (total > 0xffff) {
        total >>= 1;
        done  >>= 1;
    }
    if (total == 0)
        total = 1;
    if (done > total)
        done = total;

    percent = done * 100 / total;
    fill    = done * inner_w / total;
    if ((percent != prog_percent) || (fill != prog_fill)) {
        prog_percent = percent;
        prog_fill    = fill;
        draw_progress();
    }
}

/*
 * progress_clear
 * --------------
 * Remove the progress display of the previous operation.
 */
static void
progress_clear(void)
{
    if (prog_percent >= 0) {
        prog_percent = -1;
        prog_fill    = 0;
        draw_progress();
    }
}

/*
 * poll_abort
 * ----------
 * Handle window events while an operation is in progress. Only the Stop
 * gadget and window refresh are honored. Returns non-zero if the user
 * has requested that the operation stop.
 */
static uint
poll_abort(void)
{
    struct IntuiMessage *msg;

    while ((msg = GT_GetIMsg(window->UserPort)) != NULL) {
        ULONG class = msg->Class;
        UWORD gid   = 0;

        if (class == IDCMP_GADGETUP)
            gid = ((struct Gadget *) msg->IAddress)->GadgetID;
        GT_ReplyIMsg(msg);

        switch (class) {
            case IDCMP_REFRESHWINDOW:
                GT_BeginRefresh(window);
                draw_window();
                GT_EndRefresh(window, TRUE);
                break;
            case IDCMP_NEWSIZE:
                resize_deferred = 1;
                break;
            case IDCMP_GADGETUP:
                if (gid == GID_STOP)
                    op_abort = 1;
                break;
        }
    }
    return (op_abort);
}

/*
 * set_busy
 * --------
 * Disable gadgets and menus which may not be used while an operation is
 * in progress. on is 1 if the Stop gadget is to be enabled, or 2 if the
 * operation may not be stopped. This is reversed when the operation
 * completes.
 */
static void
set_busy(uint on)
{
    uint was_busy = busy;

    busy = on;
    op_abort = 0;
    if (on && !was_busy) {
        ClearMenuStrip(window);
    } else if (!on && was_busy) {
        ResetMenuStrip(window, menus);
        memset(shown_menu, -1, sizeof (shown_menu));
        shown_menu_save = -1;
        shown_menu_power = -1;
    }
    update_controls();

    if (!on && resize_deferred)
        window_resized();
}


/* ------------------------------------------------------------------------
 * BEC firmware
 * ------------------------------------------------------------------------ */

#define FW_FILE_MAX_SIZE (2 << 20)  // Largest file accepted as firmware

/*
 * fw_select_file
 * --------------
 * Open a file requester for the user to choose the BEC firmware file to
 * read, or (if save is set) to write. The name is left in fw_filename.
 * Returns non-zero if a file was chosen.
 */
static uint
fw_select_file(const char *title, uint save)
{
    struct FileRequester *fr;
    char                  drawer[256];
    uint                  chosen = 0;

    if (AslBase == NULL) {
        show_error("asl.library could not be opened.");
        return (0);
    }

    /* Start the requester at the location of the previous firmware file */
    strcpy(drawer, fw_filename);
    *PathPart((STRPTR) drawer) = '\0';

    fr = AllocAslRequestTags(ASL_FileRequest,
                             ASLFR_Window, (ULONG) window,
                             ASLFR_SleepWindow, TRUE,
                             ASLFR_TitleText, (ULONG) title,
                             ASLFR_InitialDrawer, (ULONG) drawer,
                             ASLFR_InitialFile,
                                 (ULONG) FilePart((STRPTR) fw_filename),
                             ASLFR_DoSaveMode, save ? TRUE : FALSE,
                             ASLFR_RejectIcons, TRUE,
                             TAG_DONE);
    if (fr == NULL) {
        show_error("Failed to open file requester");
        return (0);
    }
    if (AslRequest(fr, NULL) && (fr->fr_File[0] != '\0')) {
        strncpy(drawer, (char *) fr->fr_Drawer, sizeof (drawer) - 1);
        drawer[sizeof (drawer) - 1] = '\0';
        if (AddPart((STRPTR) drawer, fr->fr_File, sizeof (drawer))) {
            strcpy(fw_filename, drawer);
            chosen = 1;
        } else {
            show_error("File name is too long");
        }
    }
    FreeAslRequest(fr);
    return (chosen);
}

/*
 * fw_id_text
 * ----------
 * Returns the firmware version and build date/time of a bec_id_t as
 * text. Each call uses one of two static buffers, so that two results
 * may be used at the same time.
 */
static const char *
fw_id_text(const bec_id_t *bid)
{
    static char  bufs[2][48];
    static uint  which;
    char        *buf = bufs[which ^= 1];

    sprintf(buf, "%u.%u built %02u%02u-%02u-%02u %02u:%02u:%02u",
            bid->bid_version[0], bid->bid_version[1],
            bid->bid_date[0], bid->bid_date[1],
            bid->bid_date[2], bid->bid_date[3],
            bid->bid_time[0], bid->bid_time[1], bid->bid_time[2]);
    return (buf);
}

/*
 * fw_id_compare
 * -------------
 * Compare the version and build date/time of two firmware identities.
 * Returns less than 0 if the first is older than the second, 0 if they
 * are the same, and more than 0 if the first is newer.
 */
static int
fw_id_compare(const bec_id_t *id1, const bec_id_t *id2)
{
    int diff;

    if (id1->bid_version[0] != id2->bid_version[0])
        return ((int) id1->bid_version[0] - (int) id2->bid_version[0]);
    if (id1->bid_version[1] != id2->bid_version[1])
        return ((int) id1->bid_version[1] - (int) id2->bid_version[1]);
    diff = memcmp(id1->bid_date, id2->bid_date, sizeof (id1->bid_date));
    if (diff != 0)
        return (diff);
    return (memcmp(id1->bid_time, id2->bid_time, 3));
}

/*
 * fw_file_load
 * ------------
 * Read the firmware file into memory allocated with AllocMem() and
 * identify it. The caller must FreeMem() the buffer when done.
 * Returns non-zero on failure, which has been reported to the user.
 */
static uint
fw_file_load(uint8_t **fbufp, uint *fbuf_sizep, bec_id_t *file_id)
{
    const char *name = (const char *) FilePart((STRPTR) fw_filename);
    uint8_t    *fbuf;
    LONG        fsize;
    BPTR        fh;

    fh = Open((STRPTR) fw_filename, MODE_OLDFILE);
    if (fh == 0) {
        show_error("Failed to open \"%s\"\n%s", name, dos_error());
        return (1);
    }
    fsize = -1;
    if (Seek(fh, 0, OFFSET_END) >= 0)
        fsize = Seek(fh, 0, OFFSET_BEGINNING);
    if ((fsize <= 0) || (fsize > FW_FILE_MAX_SIZE)) {
        Close(fh);
        if (fsize <= 0)
            show_error("\"%s\" is empty or its size could not be "
                       "determined.", name);
        else
            show_error("\"%s\" is too large to be BEC firmware.", name);
        return (1);
    }
    fbuf = AllocMem(fsize, MEMF_PUBLIC);
    if (fbuf == NULL) {
        Close(fh);
        show_error("Failed to allocate memory");
        return (1);
    }
    if (Read(fh, fbuf, fsize) != fsize) {
        show_error("Failed to read \"%s\"\n%s", name, dos_error());
        Close(fh);
        FreeMem(fbuf, fsize);
        return (1);
    }
    Close(fh);

    if (fw_file_identify(fbuf, fsize, file_id) != FW_STATUS_OK) {
        show_error("\"%s\" is not a BEC firmware image.", name);
        FreeMem(fbuf, fsize);
        return (1);
    }
    *fbufp      = fbuf;
    *fbuf_sizep = fsize;
    return (0);
}

/*
 * fw_get_id
 * ---------
 * Identify the firmware which the BEC is running. Returns non-zero on
 * failure, which has been reported to the user.
 */
static uint
fw_get_id(bec_id_t *bid)
{
    uint rc = fw_identify(bid);

    if (rc != 0)
        show_error("BEC is not answering\n%s", bec_err(rc));
    return (rc);
}

/*
 * fw_progress_begin
 * -----------------
 * Begin a new phase of a firmware operation: update the status text and
 * reset the progress bar.
 */
static void
fw_progress_begin(const char *what)
{
    prog_percent = 0;
    prog_fill    = 0;
    set_status("%s BEC firmware", what);
    draw_progress();
}

/*
 * fw_progress_cb
 * --------------
 * Progress callback of the firmware routines. If arg is not NULL, the
 * operation may not be stopped by the user.
 */
static uint
fw_progress_cb(uint done, uint total, void *arg)
{
    progress_update(done, total);
    if (poll_abort() && (arg == NULL) && (done < total))
        return (1);
    return (0);
}

/*
 * fw_show_failure
 * ---------------
 * Report the failure of a firmware transfer with the BEC.
 */
static void
fw_show_failure(const char *what, uint status)
{
    switch (status) {
        case FW_STATUS_MSG:
            show_error("Firmware %s failed at offset 0x%x: %s", what,
                       fw_diag.fwd_offset, bec_err(fw_diag.fwd_rc));
            break;
        case FW_STATUS_BAD_REPLY:
            show_error("Unexpected BEC reply during firmware %s at offset "
                       "0x%x", what, fw_diag.fwd_offset);
            break;
        case FW_STATUS_NO_MEM:
            show_error("Failed to allocate memory");
            break;
        case FW_STATUS_MISMATCH:
            show_error("Firmware does not match file: %u bytes differ, "
                       "first at offset 0x%x",
                       fw_diag.fwd_miscompares, fw_diag.fwd_first_bad);
            break;
    }
}

/*
 * fw_verify
 * ---------
 * Compare the firmware in the BEC with the firmware image in memory,
 * and report the result. prefix begins the status line on success.
 * Returns non-zero if the firmware was not verified.
 */
static uint
fw_verify(const uint8_t *fbuf, uint fw_size, const char *prefix, uint may_stop)
{
    static uint8_t no_stop;
    uint           status;

    fw_progress_begin("Verifying");
    status = fw_verify_image(fbuf, fw_size, fw_progress_cb,
                             may_stop ? NULL : &no_stop);
    switch (status) {
        case FW_STATUS_OK:
            set_status("%s (%u bytes)", prefix, fw_size);
            break;
        case FW_STATUS_STOPPED:
            set_status("Firmware verify stopped");
            break;
        case FW_STATUS_MISMATCH:
            set_status("Firmware does not match file");
            break;
        default:
            set_status("Firmware verify failed");
            break;
    }
    fw_show_failure("verify", status);
    return (status != FW_STATUS_OK);
}

/*
 * op_fw_verify
 * ------------
 * Verify that the firmware in the BEC matches a firmware file. If the
 * version, build date/time, or size of the running firmware differ from
 * the file, that is reported without reading the firmware.
 */
static void
op_fw_verify(void)
{
    bec_id_t   bid;
    bec_id_t   file_id;
    uint8_t   *fbuf;
    uint       fbuf_size;
    uint       updater;

    if (!fw_select_file("Firmware file to verify", 0) ||
        fw_file_load(&fbuf, &fbuf_size, &file_id))
        return;

    if (fw_get_id(&bid) != 0)
        goto done;

    /*
     * The updater reports its own version and build date/time, but the
     * size of the firmware in flash, so only the size can be checked.
     */
    updater = fw_in_updater(&bid);
    if (updater ? (bid.bid_size != file_id.bid_size) :
                  !fw_id_match(&bid, &file_id)) {
        set_status("Firmware does not match file");
        show_notice("BEC firmware does not match \"%s\"\n\n"
                    "%s %s  Size %u\n"
                    "File:    %s  Size %u",
                    FilePart((STRPTR) fw_filename),
                    updater ? "Updater:" : "Running:",
                    fw_id_text(&bid), (uint) bid.bid_size,
                    fw_id_text(&file_id), (uint) file_id.bid_size);
        goto done;
    }

    set_busy(1);
    (void) fw_verify(fbuf, file_id.bid_size, "Firmware matches file", 1);
    set_busy(0);
done:
    FreeMem(fbuf, fbuf_size);
}

/*
 * op_fw_read
 * ----------
 * Save the firmware in the BEC to a file.
 */
static void
op_fw_read(void)
{
    const char *name;
    bec_id_t    bid;
    uint8_t    *rbuf;
    uint        fw_size;
    uint        offset;
    uint        len;
    uint        failed = 1;
    BPTR        lock;
    BPTR        fh;

    if (fw_get_id(&bid) != 0)
        return;
    fw_size = bid.bid_size;
    if (fw_size == 0) {
        show_error("BEC reported firmware size 0 (it may be too old to "
                   "be read)");
        return;
    }

    if (!fw_select_file("Save firmware to file", 1))
        return;
    name = (const char *) FilePart((STRPTR) fw_filename);

    lock = Lock((STRPTR) fw_filename, ACCESS_READ);
    if (lock != 0) {
        UnLock(lock);
        if (ask("Replace|Cancel", "\"%s\" already exists.\nReplace it with "
                "the BEC firmware?", name) == 0) {
            return;
        }
    }

    rbuf = AllocMem(FW_READ_BUF_SIZE, MEMF_PUBLIC);
    if (rbuf == NULL) {
        show_error("Failed to allocate memory");
        return;
    }
    fh = Open((STRPTR) fw_filename, MODE_NEWFILE);
    if (fh == 0) {
        show_error("Failed to open \"%s\" for write\n%s", name, dos_error());
        FreeMem(rbuf, FW_READ_BUF_SIZE);
        return;
    }

    set_busy(1);
    memset(&fw_diag, 0, sizeof (fw_diag));
    fw_progress_begin("Reading");
    for (offset = 0; offset < fw_size; offset += len) {
        if (fw_progress_cb(offset, fw_size, NULL)) {
            set_status("Firmware read stopped");
            goto fail;
        }
        len = fw_read_chunk(offset, fw_size, rbuf);
        if (len == 0) {
            set_status("Firmware read failed");
            fw_show_failure("read", (fw_diag.fwd_rc != 0) ?
                            FW_STATUS_MSG : FW_STATUS_BAD_REPLY);
            goto fail;
        }
        if (Write(fh, rbuf + sizeof (bec_fw_rw_t), len) != (LONG) len) {
            set_status("Firmware read failed");
            show_error("Failed to write to \"%s\"\n%s", name, dos_error());
            goto fail;
        }
    }
    (void) fw_progress_cb(fw_size, fw_size, NULL);
    failed = 0;
    set_status("Firmware saved to file (%u bytes)", fw_size);

fail:
    Close(fh);
    if (failed)
        DeleteFile((STRPTR) fw_filename);  // Do not leave a partial image
    FreeMem(rbuf, FW_READ_BUF_SIZE);
    set_busy(0);
}

/*
 * op_fw_write
 * -----------
 * Update the BEC firmware from a firmware file. The BEC firmware updater
 * is started, the image is sent to it, and the BEC is then restarted in
 * the new firmware, which is verified against the file.
 *
 * The write may not be stopped by the user, as that would leave the BEC
 * in its firmware updater with incomplete firmware.
 */
static void
op_fw_write(void)
{
    const char *caution = "";
    bec_id_t    bid;
    bec_id_t    file_id;
    uint8_t    *fbuf;
    uint        fbuf_size;
    uint        fw_size;
    uint        updater;
    uint        status;
    int         diff;

    if (!fw_select_file("Firmware file to write", 0) ||
        fw_file_load(&fbuf, &fbuf_size, &file_id))
        return;
    fw_size = file_id.bid_size;

    if (fw_get_id(&bid) != 0)
        goto done;
    updater = fw_in_updater(&bid);
    if (!updater && ((bid.bid_features & BID_FEATURE_CAN_FW_UPDATE) == 0)) {
        show_error("BEC firmware does not support firmware update from "
                   "the Amiga");
        goto done;
    }

    /* The updater does not report the version of the firmware in flash */
    if (!updater) {
        diff = fw_id_compare(&file_id, &bid);
        if (diff == 0)
            caution = "\nThis is the SAME firmware that the BEC is running.\n";
        else if (diff < 0)
            caution = "\nWARNING: this is OLDER firmware than the BEC "
                      "is running.\n";
    }

    if (ask("Write|Cancel",
            "Write firmware \"%s\" to BEC?\n\n"
            "%s %s\n"
            "File:    %s\n"
            "%s\n"
            "Do not reset or power off the Amiga during the update.\n"
            "USB devices are not available until it completes.",
            FilePart((STRPTR) fw_filename),
            updater ? "Updater:" : "Running:",
            fw_id_text(&bid), fw_id_text(&file_id), caution) == 0) {
        goto done;
    }

    set_busy(2);

    /* Start the firmware updater, unless it's already running */
    if (!updater) {
        set_status("Starting BEC firmware updater");
        status = fw_updater_start(&bid);
        if (status != FW_STATUS_OK) {
            set_status("Firmware write failed");
            if (status == FW_STATUS_NO_UPDATER)
                show_error("BEC firmware updater did not start");
            else
                show_error("BEC firmware updater did not start\n%s",
                           bec_err(fw_diag.fwd_rc));
            goto fail;
        }
    }

    fw_progress_begin("Writing");
    status = fw_write_image(fbuf, fw_size, fw_progress_cb, &bid);
    if (status != FW_STATUS_OK) {
        set_status("Firmware write failed");
        fw_show_failure("write", status);
        show_notice("The firmware write is incomplete. The BEC\n"
                    "firmware updater is still running.\n\n"
                    "Use Firmware / Write again to complete the update.");
        goto fail;
    }

    /* Restart the BEC in the new firmware */
    set_status("Starting new BEC firmware");
    status = fw_updater_finish(&bid);
    if (status != FW_STATUS_OK) {
        set_status("Firmware write failed");
        if (status == FW_STATUS_IN_UPDATER)
            show_error("BEC is still running the firmware updater");
        else
            show_error("BEC did not restart in the new firmware\n%s",
                       bec_err(fw_diag.fwd_rc));
        goto fail;
    }

    if (!fw_id_match(&bid, &file_id)) {
        set_status("Firmware does not match file");
        show_notice("BEC firmware does not match \"%s\"\n\n"
                    "Running: %s  Size %u\n"
                    "File:    %s  Size %u",
                    FilePart((STRPTR) fw_filename),
                    fw_id_text(&bid), (uint) bid.bid_size,
                    fw_id_text(&file_id), (uint) file_id.bid_size);
        goto fail;
    }

    /* No part of a firmware write may be stopped, including its verify */
    (void) fw_verify(fbuf, fw_size, "Firmware written and verified", 0);

fail:
    /*
     * Show what the BEC is now running. The status of the firmware
     * operation is kept.
     */
    {
        char keep[sizeof (status_text)];
        uint was_dirty;

        strcpy(keep, status_text);
        set_busy(0);
        pull_edits();
        was_dirty = settings_dirty();
        if (bec_load(0) == 0)
            bec_arrived(was_dirty);
        else
            bec_lost();
        set_status("%s", keep);
    }
done:
    FreeMem(fbuf, fbuf_size);
}


/* ------------------------------------------------------------------------
 * Power and reset
 * ------------------------------------------------------------------------ */

/*
 * bec_control
 * -----------
 * Send a BEC_CMD_CONTROL operation (BC_*) to the BEC. This is not retried,
 * as most of the operations must not be done twice. Returns the message
 * status, which is 0 on success.
 */
static uint
bec_control(uint op)
{
    uint8_t req = op;

    return (send_cmd(BEC_CMD_CONTROL, &req, sizeof (req), NULL, 0, NULL));
}

/*
 * control_confirm
 * ---------------
 * Ask the user to confirm an operation which will stop the Amiga. Returns
 * non-zero if the operation should be done.
 */
static uint
control_confirm(const char *button, const char *what)
{
    char buttons[40];

    pull_edits();
    sprintf(buttons, "%s|Cancel", button);
    return (ask(buttons, "%s?\n\nPrograms which are running will be stopped,\n"
                "and data which has not been saved will be lost.%s", what,
                settings_dirty() ?
                "\n\nChanges have not been saved to BEC." : "") != 0);
}

/*
 * control_do
 * ----------
 * Perform a BEC control operation and report the result in the status
 * line, with a requester on failure.
 */
static void
control_do(uint op, const char *what)
{
    uint rc = bec_control(op);

    if (rc == 0) {
        set_status("%s requested", what);
    } else {
        set_status("%s failed", what);
        show_error("%s failed\n%s", what, bec_err(rc));
    }
}

/*
 * usb_power_cycle
 * ---------------
 * Power off the BEC USB ports, wait, and then power them on again.
 */
static void
usb_power_cycle(void)
{
    uint rc;
    uint tries;

    rc = bec_control(BC_POWER_OFF_USB);
    if (rc != 0) {
        set_status("USB power cycle failed");
        show_error("Failed to power off BEC USB ports\n%s", bec_err(rc));
        return;
    }
    set_busy(2);
    set_status("USB power is off");
    Delay(USB_CYCLE_TICKS);

    /* Powering on may safely be repeated */
    for (tries = 0; tries < 5; tries++) {
        uint8_t req = BC_POWER_ON_USB;

        rc = send_cmd_retry(BEC_CMD_CONTROL, &req, sizeof (req), NULL, 0,
                            NULL);
        if (rc == 0)
            break;
        Delay(10);
    }
    (void) poll_abort();  // Discard events from while the window was busy
    set_busy(0);
    if (rc == 0) {
        set_status("USB power cycled");
    } else {
        set_status("USB power on failed");
        show_error("USB power is still off; failed to power on: %s",
                   bec_err(rc));
    }
}

/*
 * ac_poweron_set
 * --------------
 * Change whether the Amiga powers on when AC power is restored. The BEC
 * stores this setting immediately.
 */
static void
ac_poweron_set(uint on)
{
    uint rc = bec_control(on ? BC_POWER_AC_ON : BC_POWER_AC_OFF);

    if (rc == 0) {
        state.bcg_ac_poweron = on;
        set_status("AC poweron is %s", on ? "On" : "Off");
    } else {
        set_status("AC poweron change failed");
        show_error("Failed to change AC poweron\n%s", bec_err(rc));
    }
    update_controls();  // Checkmark shows what the BEC has
}


/* ------------------------------------------------------------------------
 * Menus and events
 * ------------------------------------------------------------------------ */

/*
 * show_about
 * ----------
 * Display information about this program.
 */
static void
show_about(void)
{
    (void) ask("OK",
               PROGRAM_NAME" "VERSION"\n"
               "Built "BUILD_DATE" "BUILD_TIME"\n"
               "\n"
               "Workbench utility for the AmigaPCI Board\n"
               "Environment Controller (BEC): sensors, fan,\n"
               "power, reset, and firmware update.\n"
               "\n"
               "BEC firmware %u.%u\n"
               "Built %02u%02u-%02u-%02u %02u:%02u:%02u\n"
               "Message interface: %s\n"
               "\n"
               "\xA9 Chris Hooper\n"
               "https://github.com/AmigaPCI/AmigaPCI-Software",
               id.bid_version[0], id.bid_version[1],
               id.bid_date[0], id.bid_date[1],
               id.bid_date[2], id.bid_date[3],
               id.bid_time[0], id.bid_time[1], id.bid_time[2],
               online ? interface_name() : "No BEC response");
}

/*
 * quit_confirm
 * ------------
 * Returns non-zero if the program may exit. If there are changes which
 * have not been saved, the user is asked what to do with them.
 */
static uint
quit_confirm(void)
{
    LONG choice;

    pull_edits();
    if (settings_dirty() == 0)
        return (1);
    choice = ask("Save|Discard|Cancel",
                 "Changes have not been saved to BEC.");
    if (choice == 0)
        return (0);  // Cancel
    if (choice == 1) {
        settings_save();
        return (settings_dirty() == 0);
    }
    return (1);
}

/*
 * settings_reload
 * ---------------
 * Discard any edits, and acquire everything from the BEC again.
 */
static void
settings_reload(void)
{
    pull_edits();
    if (settings_dirty() &&
        (ask("Reload|Cancel", "Discard changes which have not been saved?")
         == 0)) {
        return;
    }
    bec_reload(1);
    if (online)
        set_status("Settings loaded from BEC");
}

/*
 * handle_esc
 * ----------
 * Called for every key press and gadget or menu selection. ESC twice in
 * a row exits the program without saving. The first ESC shows a warning,
 * which is removed by any other input.
 *
 * Returns non-zero if the program should exit.
 */
static uint
handle_esc(uint saw_esc)
{
    if (saw_esc) {
        if (esc_warned)
            return (1);
        strcpy(status_saved, status_text);
        set_status("Press ESC again to exit without saving");
        esc_warned = 1;
        draw_uptime();  // The monitor window shows the warning there
    } else if (esc_warned) {
        set_status("%s", status_saved);
        draw_uptime();
    }
    return (0);
}

/*
 * handle_gadget
 * -------------
 * Handle a gadget event from the window.
 */
static void
handle_gadget(UWORD gid)
{
    if (gadgets == NULL)
        return;

    if ((gid == GID_SAVE) || (gid == GID_RELOAD))
        progress_clear();  // Buttons remove progress of the last operation

    switch (gid) {
        case GID_SAVE:
            settings_save();
            break;
        case GID_RELOAD:
            settings_reload();
            return;
    }
    pull_edits();
    update_controls();
}

/*
 * handle_key
 * ----------
 * Handle a key press in the window. These are the keys which are
 * underlined in the gadget text.
 */
static void
handle_key(UWORD code)
{
    struct Gadget *gad = NULL;

    if ((gadgets == NULL) || busy)
        return;

    switch (tolower(code)) {
        case 's':
            if (shown_enable[GID_SAVE] == 1)
                handle_gadget(GID_SAVE);
            return;
        case 'r':
            handle_gadget(GID_RELOAD);
            return;
        case 'a':
            if ((gadget_fan_auto != NULL) &&
                (shown_enable[GID_FAN_AUTO] == 1)) {
                pull_edits();
                edit.fan_auto = !edit.fan_auto;
                GT_SetGadgetAttrs(gadget_fan_auto, window, NULL,
                                  GTCB_Checked, edit.fan_auto, TAG_DONE);
                update_controls();
            }
            return;
        case 'n':
            gad = gadget_name;
            break;
        case 'f':
            gad = gadget_fan_speed;
            break;
        case 'i':
            gad = gadget_fan_min;
            break;
        case 'm':
            gad = gadget_fan_rpm;
            break;
        case 't':
            gad = gadget_temp_min;
            break;
        case 'x':
            gad = gadget_temp_max;
            break;
    }
    if ((gad != NULL) && (shown_enable[gad->GadgetID] == 1))
        ActivateGadget(gad, window, NULL);
}

/*
 * The menu strip. Positions of the menus and items must match MENUNUM_*,
 * and the AC poweron entries must be at NEWMENU_AC.
 */
#define MENU_TITLE(name) \
        { NM_TITLE, (STRPTR) (name), NULL, 0, 0, NULL }
#define MENU_ITEM(name, key, mid) \
        { NM_ITEM, (STRPTR) (name), (STRPTR) (key), 0, 0, (APTR) (mid) }
#define MENU_BAR \
        { NM_ITEM, NM_BARLABEL, NULL, 0, 0, NULL }

static struct NewMenu newmenus[] = {
    MENU_TITLE("BEC"),
    MENU_ITEM("About...",          "?",  MENU_ABOUT),
    MENU_ITEM("Save to BEC",       "S",  MENU_SAVE),
    MENU_ITEM("Reload from BEC",   "R",  MENU_RELOAD),
    MENU_BAR,
    MENU_ITEM("Quit",              "Q",  MENU_QUIT),

    MENU_TITLE("Firmware"),
    MENU_ITEM("Write...",          NULL, MENU_FW_WRITE),
    MENU_ITEM("Read...",           NULL, MENU_FW_READ),
    MENU_ITEM("Verify...",         NULL, MENU_FW_VERIFY),

    MENU_TITLE("Power"),
    MENU_ITEM("Power Off...",      NULL, MENU_POWER_OFF),
    MENU_ITEM("Power Cycle...",    NULL, MENU_POWER_CYCLE),
    MENU_ITEM("USB Power Cycle",   NULL, MENU_USB_CYCLE),
    MENU_BAR,
    MENU_ITEM("AC poweron",        NULL, MENU_AC_TOGGLE),  // NEWMENU_AC
    MENU_ITEM("AC poweron: Off",   NULL, MENU_AC_OFF),

    MENU_TITLE("Reset"),
    MENU_ITEM("Reset Amiga...",      NULL, MENU_RESET_AMIGA),
    MENU_ITEM("Long reset Amiga...", NULL, MENU_RESET_LONG),
    MENU_ITEM("Reset BEC",           NULL, MENU_RESET_BEC),
    MENU_ITEM("Reset USB",           NULL, MENU_RESET_USB),

    { NM_END, NULL, NULL, 0, 0, NULL },
};

/*
 * menus_create
 * ------------
 * Create the menu strip and attach it to the window, replacing any
 * previous menu strip. BEC firmware which reports the AC poweron setting
 * gets a menu item with a checkmark. Other firmware gets separate menu
 * items to turn the setting on and off. Returns non-zero on failure.
 */
static uint
menus_create(void)
{
    struct NewMenu *nm = &newmenus[NEWMENU_AC];

    if (menus != NULL) {
        ClearMenuStrip(window);
        FreeMenus(menus);
        menus = NULL;
    }

    menu_ac_feature = ac_feature;
    menu_ac_checked = (ac_feature && state_valid && state.bcg_ac_poweron);
    if (ac_feature) {
        nm[0].nm_Label    = (STRPTR) "AC poweron";
        nm[0].nm_Flags    = CHECKIT | MENUTOGGLE |
                            (menu_ac_checked ? CHECKED : 0);
        nm[0].nm_UserData = (APTR) MENU_AC_TOGGLE;
        nm[1].nm_Type     = NM_ITEM | NM_IGNORE;
    } else {
        nm[0].nm_Label    = (STRPTR) "AC poweron: On";
        nm[0].nm_Flags    = 0;
        nm[0].nm_UserData = (APTR) MENU_AC_ON;
        nm[1].nm_Type     = NM_ITEM;
    }

    menus = CreateMenusA(newmenus, NULL);
    if (menus == NULL)
        return (1);

    if (LayoutMenus(menus, visualinfo,
                    GTMN_NewLookMenus, TRUE,
                    TAG_DONE) == FALSE) {
        FreeMenus(menus);
        menus = NULL;
        return (1);
    }
    SetMenuStrip(window, menus);
    memset(shown_menu, -1, sizeof (shown_menu));
    shown_menu_save = -1;
    shown_menu_power = -1;
    return (0);
}

/*
 * handle_menu
 * -----------
 * Handle a menu selection. Returns non-zero if the program should exit.
 *
 * Only the first item of a multiple selection is handled. These items
 * start operations which should not be chained, and Intuition links an
 * item to itself when it is selected twice, which would repeat forever.
 */
static uint
handle_menu(UWORD code)
{
    uint quit = 0;

    while ((code != MENUNULL) && !quit && (menus != NULL)) {
        struct MenuItem *item = ItemAddress(menus, code);
        uint             mid;

        if (item == NULL)
            break;
        mid  = (uint) GTMENUITEM_USERDATA(item);
        code = MENUNULL;

        progress_clear();  // Remove progress of the last operation
        switch (mid) {
            case MENU_ABOUT:
                show_about();
                break;
            case MENU_SAVE:
                settings_save();
                break;
            case MENU_RELOAD:
                settings_reload();
                break;
            case MENU_QUIT:
                quit = quit_confirm();
                break;
            case MENU_FW_WRITE:
                op_fw_write();
                break;
            case MENU_FW_READ:
                op_fw_read();
                break;
            case MENU_FW_VERIFY:
                op_fw_verify();
                break;
            case MENU_POWER_OFF:
                if (control_confirm("Power Off", "Power off the Amiga"))
                    control_do(BC_POWER_OFF, "Power off");
                break;
            case MENU_POWER_CYCLE:
                if (control_confirm("Power Cycle", "Power cycle the Amiga"))
                    control_do(BC_POWER_CYCLE, "Power cycle");
                break;
            case MENU_USB_CYCLE:
                usb_power_cycle();
                break;
            case MENU_AC_TOGGLE:
                menu_ac_checked = (item->Flags & CHECKED) ? 1 : 0;
                ac_poweron_set(menu_ac_checked);
                break;
            case MENU_AC_ON:
                ac_poweron_set(1);
                break;
            case MENU_AC_OFF:
                ac_poweron_set(0);
                break;
            case MENU_RESET_AMIGA:
                if (control_confirm("Reset", "Reset the Amiga"))
                    control_do(BC_RESET_AMIGA, "Amiga reset");
                break;
            case MENU_RESET_LONG:
                if (control_confirm("Reset", "Long reset the Amiga"))
                    control_do(BC_RESET_AMIGA_LONG, "Amiga long reset");
                break;
            case MENU_RESET_BEC:
                control_do(BC_RESET_BEC, "BEC reset");
                poll_fails = 0;
                break;
            case MENU_RESET_USB:
                control_do(BC_RESET_USB, "USB reset");
                break;
        }
    }
    pull_edits();
    update_controls();
    return (quit);
}

/*
 * instance_check
 * --------------
 * Only one BECTool runs at a time. If another is already running, it is
 * asked to bring its window to the front, and non-zero is returned.
 * Otherwise, the port which later instances will find is created.
 */
static uint
instance_check(void)
{
    struct MsgPort *port;
    struct MsgPort *reply = CreateMsgPort();
    struct Message  msg;

    instance_port = CreateMsgPort();

    Forbid();
    port = FindPort((STRPTR) PROGRAM_NAME);
    if (port != NULL) {
        if (reply != NULL) {
            memset(&msg, 0, sizeof (msg));
            msg.mn_Node.ln_Type = NT_MESSAGE;
            msg.mn_ReplyPort    = reply;
            msg.mn_Length       = sizeof (msg);
            PutMsg(port, &msg);
        }
    } else if (instance_port != NULL) {
        instance_port->mp_Node.ln_Name = (char *) PROGRAM_NAME;
        instance_port->mp_Node.ln_Pri  = 0;
        AddPort(instance_port);
    }
    Permit();

    if (port != NULL) {
        if (reply != NULL) {
            WaitPort(reply);
            (void) GetMsg(reply);
            DeleteMsgPort(reply);
        }
        if (instance_port != NULL)
            DeleteMsgPort(instance_port);
        instance_port = NULL;
        return (1);
    }
    if (reply != NULL)
        DeleteMsgPort(reply);
    return (0);
}

static void
instance_close(void)
{
    struct Message *msg;

    if (instance_port == NULL)
        return;
    RemPort(instance_port);
    while ((msg = GetMsg(instance_port)) != NULL)
        ReplyMsg(msg);
    DeleteMsgPort(instance_port);
    instance_port = NULL;
}

/*
 * event_loop
 * ----------
 * Handle event messages from Intuition, the refresh timer, and other
 * instances of this program until the window is closed.
 */
static void
event_loop(void)
{
    struct IntuiMessage *msg;
    struct Message      *imsg;
    ULONG                sig_window = BIT(window->UserPort->mp_SigBit);
    ULONG                sig_timer  = 0;
    ULONG                sig_inst   = 0;
    ULONG                sigs;
    uint                 done = 0;

    if (timer_open)
        sig_timer = BIT(timer_port->mp_SigBit);
    if (instance_port != NULL)
        sig_inst = BIT(instance_port->mp_SigBit);

    timer_start();
    while (!done) {
        sigs = Wait(sig_window | sig_timer | sig_inst | SIGBREAKF_CTRL_C);

        if (sigs & SIGBREAKF_CTRL_C)
            break;

        if (sigs & sig_inst) {
            /* Another BECTool was started: show the user this window */
            while ((imsg = GetMsg(instance_port)) != NULL) {
                ReplyMsg(imsg);
                ScreenToFront(window->WScreen);
                WindowToFront(window);
                ActivateWindow(window);
            }
        }

        if ((sigs & sig_timer) && timer_pending &&
            (GetMsg(timer_port) != NULL)) {
            timer_pending = 0;
            bec_poll();
            timer_start();
        }

        while (!done && ((msg = GT_GetIMsg(window->UserPort)) != NULL)) {
            ULONG class = msg->Class;
            UWORD code  = msg->Code;
            UWORD qual  = msg->Qualifier;
            UWORD gid   = 0;

            if (class == IDCMP_GADGETUP)
                gid = ((struct Gadget *) msg->IAddress)->GadgetID;
            GT_ReplyIMsg(msg);

            switch (class) {
                case IDCMP_CLOSEWINDOW:
                    done = quit_confirm();
                    break;
                case IDCMP_REFRESHWINDOW:
                    GT_BeginRefresh(window);
                    draw_window();
                    GT_EndRefresh(window, TRUE);
                    break;
                case IDCMP_NEWSIZE:
                    window_resized();
                    break;
                case IDCMP_INTUITICKS:
                    /* Notice edits to string gadgets as they are made */
                    pull_edits();
                    update_controls();

                    /* Resize of the window did not happen */
                    if ((resize_wait != 0) && (++resize_wait > 20))
                        window_resized();
                    break;
                case IDCMP_VANILLAKEY:
                    /*
                     * Repeated keys are ignored. Interrupts are disabled
                     * while a message is exchanged with the BEC over the
                     * keyboard interface, where a key up may be lost. A
                     * key which then repeats must not repeat its action.
                     */
                    if (qual & IEQUALIFIER_REPEAT)
                        break;
                    done = handle_esc(code == ESC_CODE);
                    if (!done && (code != ESC_CODE))
                        handle_key(code);
                    break;
                case IDCMP_GADGETUP:
                    /* ESC ended the editing of a string gadget */
                    done = handle_esc((gid <= GID_TEMP_MAX) &&
                                      (gid != GID_FAN_AUTO) &&
                                      (code == ESC_CODE));
                    if (!done)
                        handle_gadget(gid);
                    break;
                case IDCMP_MENUPICK:
                    if (qual & IEQUALIFIER_REPEAT)
                        break;  // Repeated menu shortcut key
                    if (code != MENUNULL)
                        (void) handle_esc(0);
                    done = handle_menu(code);
                    break;
            }
        }
    }
}

/*
 * font_try
 * --------
 * Open the specified font and find a window layout for it which fits
 * within the specified size. Returns 0 if the font is usable. Otherwise
 * the font is closed and non-zero is returned.
 */
static uint
font_try(const struct TextAttr *attr, WORD max_w, WORD max_h)
{
    uint style;

    font_attr = *attr;
    font = OpenFont(&font_attr);
    if (font == NULL)
        return (1);

    /* The layout requires a fixed width font of the size requested */
    if (((font->tf_Flags & FPF_PROPORTIONAL) == 0) &&
        (font->tf_YSize == attr->ta_YSize) && (font->tf_XSize > 0)) {
        for (style = 0; style < LAYOUT_STYLES; style++) {
            layout_compute(style, 0);
            if ((lay.width <= max_w) && (lay.inner_h <= max_h)) {
                lay_style = style;
                return (0);
            }
        }
    }
    CloseFont(font);
    font = NULL;
    return (1);
}

/*
 * window_open
 * -----------
 * Open the window on the default public screen (Workbench). Returns
 * non-zero on failure.
 */
static uint
window_open(void)
{
    struct TextFont *sysfont = GfxBase->DefaultFont;
    struct TextAttr  sysattr;
    WORD             zoom[4];
    WORD             max_w;
    WORD             max_h;
    WORD             left;
    WORD             top;

    screen = LockPubScreen(NULL);
    if (screen == NULL)
        return (1);

    visualinfo = GetVisualInfoA(screen, NULL);
    drawinfo   = GetScreenDrawInfo(screen);
    if (visualinfo == NULL)
        return (1);

    if (drawinfo != NULL) {
        pen_text     = drawinfo->dri_Pens[TEXTPEN];
        pen_back     = drawinfo->dri_Pens[BACKGROUNDPEN];
        pen_fill     = drawinfo->dri_Pens[FILLPEN];
        pen_filltext = drawinfo->dri_Pens[FILLTEXTPEN];
    }

    border_w = screen->WBorLeft + screen->WBorRight;
    border_h = screen->WBorTop + screen->Font->ta_YSize + 1 +
               screen->WBorBottom;
    max_w    = screen->Width - border_w;
    max_h    = screen->Height - border_h;

    /*
     * Use the system default font if the window will then fit on the
     * screen. Otherwise use topaz 8, even if the window doesn't fit.
     */
    if (sysfont != NULL) {
        sysattr.ta_Name  = (STRPTR) sysfont->tf_Message.mn_Node.ln_Name;
        sysattr.ta_YSize = sysfont->tf_YSize;
        sysattr.ta_Style = sysfont->tf_Style & ~FSF_TAGGED;
        sysattr.ta_Flags = sysfont->tf_Flags;
    }
    if ((sysfont == NULL) || (sysattr.ta_Name == NULL) ||
        font_try(&sysattr, max_w, max_h)) {
        if (font_try(&topaz8_attr, max_w, max_h)) {
            font_attr = topaz8_attr;
            font = OpenFont(&font_attr);
            if (font == NULL)
                return (1);
            lay_style = LAYOUT_STYLES - 1;
        }
    }

    layout_compute(lay_style, 0);
    left = (max_w > lay.width) ? (max_w - lay.width) / 2 : 0;
    top  = (max_h > lay.inner_h) ? (max_h - lay.inner_h) / 2 : 0;
    if (arg_left >= 0)
        left = arg_left;
    if (arg_top >= 0)
        top = arg_top;

    /* The zoomed window is the monitor */
    layout_compute(lay_style, 1);
    zoom[0] = left;
    zoom[1] = top;
    zoom[2] = lay.width + border_w;
    zoom[3] = lay.inner_h + border_h;
    layout_compute(lay_style, 0);

    sprintf(window_title, PROGRAM_NAME" %s", VERSION);
    window = OpenWindowTags(NULL,
                            WA_Left, left,
                            WA_Top, top,
                            WA_InnerWidth, lay.width,
                            WA_InnerHeight, lay.inner_h,
                            WA_Zoom, (ULONG) zoom,
                            WA_Title, (ULONG) window_title,
                            WA_PubScreen, (ULONG) screen,
                            WA_IDCMP, IDCMP_CLOSEWINDOW | IDCMP_REFRESHWINDOW |
                                      IDCMP_INTUITICKS | IDCMP_MENUPICK |
                                      IDCMP_NEWSIZE | IDCMP_VANILLAKEY |
                                      BUTTONIDCMP | STRINGIDCMP |
                                      INTEGERIDCMP | CHECKBOXIDCMP,
                            WA_Flags, WFLG_DRAGBAR | WFLG_DEPTHGADGET |
                                      WFLG_CLOSEGADGET | WFLG_ACTIVATE |
                                      WFLG_SMART_REFRESH,
                            WA_NewLookMenus, TRUE,
                            TAG_DONE);
    if (window == NULL)
        return (1);

    lay.ox   = window->BorderLeft;
    lay.oy   = window->BorderTop;
    border_w = window->BorderLeft + window->BorderRight;
    border_h = window->BorderTop + window->BorderBottom;
    return (menus_create());
}

/*
 * window_close
 * ------------
 * Close the window and release all resources acquired by window_open().
 */
static void
window_close(void)
{
    if (window != NULL) {
        gadgets_free();
        if (menus != NULL) {
            ClearMenuStrip(window);
            FreeMenus(menus);
            menus = NULL;
        }
        CloseWindow(window);
        window = NULL;
    }
    if (font != NULL)
        CloseFont(font);
    if (screen != NULL) {
        if (drawinfo != NULL)
            FreeScreenDrawInfo(screen, drawinfo);
        if (visualinfo != NULL)
            FreeVisualInfo(visualinfo);
        UnlockPubScreen(NULL, screen);
    }
}

/*
 * arg_value
 * ---------
 * If the argument string begins with the specified keyword (without
 * regard to case) followed by '=', the decimal value which follows is
 * stored. Returns non-zero if the keyword matched.
 */
static uint
arg_value(const char *arg, const char *keyword, int max, int *value)
{
    uint len = strlen(keyword);
    uint num;

    if ((strncasecmp(arg, keyword, len) != 0) || (arg[len] != '='))
        return (0);
    arg += len + 1;
    if ((*arg < '0') || (*arg > '9'))
        return (1);  // No value
    num = str_to_uint(arg);
    *value = (num > (uint) max) ? max : (int) num;
    return (1);
}

static uint
arg_parse(const char *arg)
{
    return (arg_value(arg, "LEFT", 32767, &arg_left) ||
            arg_value(arg, "TOP", 32767, &arg_top) ||
            arg_value(arg, "REFRESH", REFRESH_MAX, &arg_refresh));
}

/*
 * args_get
 * --------
 * Acquire settings from the program arguments, or from the tool types of
 * the program icon when started by Workbench. Returns non-zero if an
 * argument is not valid.
 */
static uint
args_get(int argc, char *argv[])
{
    static const char *const tooltypes[] = { "LEFT", "TOP", "REFRESH" };
    int arg;

    if (argc > 0) {
        for (arg = 1; arg < argc; arg++) {
            if (!arg_parse(argv[arg])) {
                printf("%s\n\nusage: %s [LEFT=<x>] [TOP=<y>] "
                       "[REFRESH=<seconds>]\n", version + 7, argv[0]);
                return (1);
            }
        }
    } else if (IconBase != NULL) {
        struct WBStartup  *wbs = (struct WBStartup *) argv;
        struct WBArg      *wbarg = wbs->sm_ArgList;
        struct DiskObject *dobj;
        BPTR               olddir;
        uint               cur;

        if ((wbs->sm_NumArgs < 1) || (wbarg->wa_Name == NULL))
            return (0);
        olddir = CurrentDir(wbarg->wa_Lock);
        dobj = GetDiskObject((STRPTR) wbarg->wa_Name);
        if (dobj != NULL) {
            for (cur = 0; cur < ARRAY_SIZE(tooltypes); cur++) {
                char  buf[40];
                CONST_STRPTR *tt = (CONST_STRPTR *) dobj->do_ToolTypes;
                char *val = (char *) FindToolType(tt,
                                                  (STRPTR) tooltypes[cur]);
                if (val != NULL) {
                    snprintf(buf, sizeof (buf), "%s=%s", tooltypes[cur], val);
                    (void) arg_parse(buf);
                }
            }
            FreeDiskObject(dobj);
        }
        (void) CurrentDir(olddir);
    }
    return (0);
}

int
main(int argc, char *argv[])
{
    int ret = 20;

    IntuitionBase = (struct IntuitionBase *)
                    OpenLibrary((STRPTR) "intuition.library", 37);
    GfxBase       = (struct GfxBase *)
                    OpenLibrary((STRPTR) "graphics.library", 37);
    GadToolsBase  = OpenLibrary((STRPTR) "gadtools.library", 37);
    AslBase       = OpenLibrary((STRPTR) "asl.library", 37);   // Optional
    IconBase      = OpenLibrary((STRPTR) "icon.library", 37);  // Optional
    if ((IntuitionBase == NULL) || (GfxBase == NULL) || (GadToolsBase == NULL))
        goto cleanup;

    if (args_get(argc, argv))
        goto cleanup;

    if (instance_check()) {
        ret = 0;  // Already running; its window was brought to the front
        goto cleanup;
    }

    /*
     * Get all information from the BEC before opening the window, as the
     * window size depends on the number of sensors. If the BEC is not
     * answering, the window is still opened, and the BEC is polled.
     */
    if (bec_load(0) == 0) {
        edit = saved;
        if (in_updater)
            set_status("BEC firmware updater is running");
        else
            set_status("BEC %u.%u is answering", id.bid_version[0],
                       id.bid_version[1]);
    } else {
        set_status("No BEC response");
    }

    (void) timer_setup();
    if (window_open()) {
        show_error("Failed to open window");
        goto cleanup_window;
    }
    draw_window();
    if (gadgets_create()) {
        show_error("Failed to create gadgets");
        goto cleanup_window;
    }

    event_loop();
    ret = 0;

cleanup_window:
    timer_close();
    window_close();
    instance_close();
cleanup:
    if (IconBase != NULL)
        CloseLibrary(IconBase);
    if (AslBase != NULL)
        CloseLibrary(AslBase);
    if (GadToolsBase != NULL)
        CloseLibrary(GadToolsBase);
    if (GfxBase != NULL)
        CloseLibrary((struct Library *) GfxBase);
    if (IntuitionBase != NULL)
        CloseLibrary((struct Library *) IntuitionBase);
    return (ret);
}
