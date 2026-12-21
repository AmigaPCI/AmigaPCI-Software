/*
 * This is free and unencumbered software released into the public domain.
 * See the LICENSE file for additional details.
 *
 * Designed by Chris Hooper in 2025.
 *
 * ---------------------------------------------------------------------
 *
 * main routine.
 */

#include <stdint.h>
#include "main.h"
#include "printf.h"
#include "led.h"
#include "gpio.h"
#include "rtc.h"
#include "timer.h"
#include "uart.h"
#include "amigartc.h"
#include "button.h"
#include "cmdline.h"
#include "clock.h"
#include "persist.h"
#include "config.h"
#include "fan.h"
#include "i2c.h"
#include "kbrst.h"
#include "keyboard.h"
#include "mouse.h"
#include "power.h"
#include "readline.h"
#include "sensor.h"
#include "spi.h"
#include "usb.h"
#include "utils.h"
#include "hiden.h"
#include "version.h"
#include <libopencm3/stm32/rcc.h>
#include <libopencm3/stm32/gpio.h>
#include <libopencm3/stm32/syscfg.h>

/* Linker script symbol: value is the firmware image size in flash */
extern uint8_t _fw_size;

/* Firmware identification, located by scanning flash (see main.h) */
const fw_info_t fw_info = {
    .fi_magic       = FW_INFO_MAGIC,
    .fi_struct_size = sizeof (fw_info_t),
    .fi_self        = &fw_info,
    .fi_version_str = &version_str,
    .fi_fw_size     = (uintptr_t) &_fw_size,
};

static void
reset_periphs(void)
{
    RCC_APB1ENR  = 0;  // Disable all peripheral clocks
    RCC_APB1RSTR = 0xffffffff;  // Reset APB1
    RCC_APB2RSTR = 0xffffffff;  // Reset APB2
    RCC_APB1RSTR = 0x00000000;  // Release APB1 reset
    RCC_APB2RSTR = 0x00000000;  // Release APB2 reset

    rcc_periph_clock_enable(RCC_SYSCFG);
    SYSCFG_MEMRM = 0; // Flash
}

void
main_poll(void)
{
    led_poll();
    sensor_poll();
    amigartc_msg_poll();  // Service BEC messages between the slow pollers so a
    config_poll();        // file-read reply is not delayed by the whole chain
    usb_poll();
    amigartc_msg_poll();
    power_poll();
    fan_poll();
    keyboard_poll();
    amigartc_msg_poll();
    kbrst_poll();
    mouse_poll();
    amigartc_poll();
    hiden_poll();
    button_poll();
}

int
main(void)
{
    reset_periphs();
    persist_init();
    reset_check();
    get_reset_reason();     // Must be done very early
    gpio_init_early();
    clock_init();
    timer_init();
//  timer_delay_msec(500);  // Just for development purposes
    uart_init();
    led_init();
    led_power(1);

    printf("\r\nAmigaPCI BEC %s\n", version_str);

    identify_cpu();
    show_reset_reason();
    config_read();
    persist.sp_board_type = config.board_type;
    persist.sp_board_rev  = config.board_rev;
    gpio_init();            // Needs UART for debug
    sensor_init();          // also starts adc_init()
    rtc_init();
    amigartc_init();
    keyboard_init();
    mouse_init();
    fan_init();
    usb_init();
    i2c_init();
    spi_init();

    rl_initialize();        // Enable command editing and history
    using_history();

    while (1) {
        main_poll();
        cmdline();
    }
}
