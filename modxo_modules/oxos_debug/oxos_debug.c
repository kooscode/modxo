// OXOS debug additions for Modxo (BSD-2-Clause, as Modxo). Turns the modchip into a boot-debugging rig for an
// Xbox: the host side is OXOS's tools/modxo/console.py; the protocol and wiring are in README.md in this folder.
//
// One USB CDC stream carries, interleaved:
//  - the emulated 16550 UART's output (COM1, stock Modxo), as plain bytes;
//  - port 0x80 (POST code) writes as the two bytes 0xFE <code> (one LPC I/O write per code on the Xbox side; queued
//    here and sent from the timer);
//  - status lines, 0xFC <text> 0x0A, from a 20 ms timer:
//      "3v3=.. lreset=.. d0=.. ior=n/addr iow=n/addr memw=n/addr memr=n/addr tr=.. rst=on/off pwr=n last-iow ..."
//        when anything changed, at most every 0.5 s, and every 5 s regardless: pin levels, the count and last
//        address of each LPC cycle type, resets and power-ups seen, and the last 8 I/O writes (port=data);
//      "trace NN: addr=data x4"  the first 48 memory reads after each power-up (the boot ROM / X-codes fetching);
//      "odd N: Raddr=data x4"    memory cycles outside the flash window 0xFF000000-0xFFFFFFFF;
//      "flash 10040000: ..."     every 5 s, the first bytes of flash bank 1 (where the BIOS image is flashed);
//    status lines are sent only while the Xbox is quiet (no I/O writes in the last tick).
//  0xFE and 0xFC are reserved: text with those bytes (binary output on COM1, e.g. a kernel debugger's packets) is
//  ambiguous for the host.
//
// From the host: 0xFD 'P' presses the power button for 2 s: OXOS_POWER_PIN at OXOS_POWER_PRESSED (see below), at
// OXOS_POWER_IDLE otherwise. Other bytes are left for the emulated UART.
//
// The stock UART and Super I/O answer only while the host holds DTR (tud_cdc_connected()); so does this module.
#include <stdio.h>
#include "pico/stdlib.h"
#include "tusb.h"
#include <modxo.h>
#include <modxo/lpc_interface.h>
#include <oxos_debug.h>
#include <modxo_pinout.h>

#ifndef OXOS_POWER_PIN
#define OXOS_POWER_PIN 28 // the Tiny's SERIRQ pin; the SERIRQ module is not registered (src/main.c)
#endif
// How the pin presses the button. 0 (default): high presses (an NPN transistor across the switch), low otherwise.
// 1: the pin is wired straight to the switch line (rp2040_zero_1_6 pinout: GPIO 6, free on a 1.6, which needs no
// D0): high otherwise, low presses, as the switch pulls the line to ground.
#ifndef OXOS_POWER_ACTIVE_LOW
#define OXOS_POWER_ACTIVE_LOW 0
#endif
#define OXOS_POWER_IDLE (OXOS_POWER_ACTIVE_LOW ? 1 : 0)
#define OXOS_POWER_PRESSED (OXOS_POWER_ACTIVE_LOW ? 0 : 1)
#define OXOS_POWER_PRESS_MS 2000

extern volatile uint32_t lpc_cycle_count[4];
extern volatile uint32_t lpc_last_address[4];
extern volatile uint32_t lpc_trace_addr[48];
extern volatile uint8_t lpc_trace_data[48];
extern volatile uint32_t lpc_trace_n;
static uint32_t oxos_trace_sent;
extern volatile uint32_t lpc_odd_addr[64];
extern volatile uint8_t lpc_odd_data[64];
extern volatile uint8_t lpc_odd_write[64];
extern volatile uint32_t lpc_odd_n;
extern volatile uint32_t lpc_iow_ring[16];
extern volatile uint32_t lpc_iow_n;
static uint32_t oxos_odd_sent, oxos_last_iow;
static volatile uint32_t oxos_resets_on, oxos_resets_off, oxos_powerups;

static repeating_timer_t oxos_timer;
static uint32_t oxos_ticks;
static uint32_t oxos_last_sig;
static char oxos_out[400];               // the next status line, built by the timer (core 0)
static volatile int oxos_line_len;       // its length once complete; 0 = free. The USB pump (core 1) sends it whole, then frees it
static volatile absolute_time_t oxos_release; // when the press ends (set by the pump on core 1, checked by the timer)
static volatile bool oxos_pressing;            // the power pin is pressed
static bool oxos_command;                      // the pump saw 0xFD: the next byte from the PC is a command

// POST codes are queued here and sent from the timer (the CDC buffer may be full when the code arrives).
static volatile uint8_t oxos_post_q[1024];
static volatile uint32_t oxos_post_head, oxos_post_tail;

static void post_write(uint16_t address, uint8_t *data)
{
    if (oxos_post_head - oxos_post_tail < sizeof oxos_post_q)
        oxos_post_q[oxos_post_head++ % sizeof oxos_post_q] = *data;
}

static void post_read(uint16_t address, uint8_t *data)
{
    *data = 0xFF;
}

static bool oxos_tick(repeating_timer_t *t)
{
    if (oxos_pressing && absolute_time_diff_us(get_absolute_time(), oxos_release) <= 0) {
        gpio_put(OXOS_POWER_PIN, OXOS_POWER_IDLE);
        oxos_pressing = false;
    }
    uint32_t iow = lpc_cycle_count[1];
    bool quiet = iow == oxos_last_iow;
    oxos_last_iow = iow;
    // Memory cycles outside the flash window, 4 per line (they show the kernel touching physical memory nobody owns).
    if (quiet && oxos_line_len == 0 && tud_cdc_connected() && oxos_odd_sent < lpc_odd_n) {
        if (lpc_odd_n - oxos_odd_sent > 64)
            oxos_odd_sent = lpc_odd_n - 64;
        int n = snprintf(oxos_out, sizeof oxos_out, "\xfc" "odd %lu:", oxos_odd_sent);
        for (int k = 0; k < 4 && oxos_odd_sent < lpc_odd_n; k++, oxos_odd_sent++) {
            uint32_t i = oxos_odd_sent % 64;
            n += snprintf(oxos_out + n, sizeof oxos_out - n, " %c%08lx=%02x", lpc_odd_write[i] ? 'W' : 'R',
                          lpc_odd_addr[i], lpc_odd_data[i]);
        }
        oxos_out[n++] = '\n';
        __dmb();
        oxos_line_len = n;
    }
    if (quiet && oxos_line_len == 0 && tud_cdc_connected() && oxos_trace_sent + 4 <= lpc_trace_n) {
        int n = snprintf(oxos_out, sizeof oxos_out, "\xfc" "trace %2lu:", oxos_trace_sent);
        for (int k = 0; k < 4; k++, oxos_trace_sent++)
            n += snprintf(oxos_out + n, sizeof oxos_out - n, " %08lx=%02x", lpc_trace_addr[oxos_trace_sent],
                          lpc_trace_data[oxos_trace_sent]);
        oxos_out[n++] = '\n';
        __dmb();
        oxos_line_len = n;
    }
    // Every 5 s: the first bytes of flash bank 1 (where the BIOS image lives) and of offset 0x70 in it.
    if (quiet && oxos_ticks % 250 == 125 && oxos_line_len == 0 && tud_cdc_connected()) {
        const volatile uint8_t *f = (const volatile uint8_t *)0x10040000;
        int n = snprintf(oxos_out, sizeof oxos_out, "\xfc" "flash 10040000:");
        for (int k = 0; k < 16; k++)
            n += snprintf(oxos_out + n, sizeof oxos_out - n, " %02x", f[k]);
        n += snprintf(oxos_out + n, sizeof oxos_out - n, " +70:");
        for (int k = 0x70; k < 0x78; k++)
            n += snprintf(oxos_out + n, sizeof oxos_out - n, " %02x", f[k]);
        oxos_out[n++] = '\n';
        __dmb();
        oxos_line_len = n;
    }
    if (++oxos_ticks % 25 == 0 && tud_cdc_connected()) {
        uint32_t sig = gpio_get(LPC_ON) | gpio_get(LPC_RESET) << 1 | gpio_get(GPIO_D0) << 2;
        for (int i = 0; i < 4; i++)
            sig = sig * 31 + lpc_cycle_count[i];
        if (quiet && (sig != oxos_last_sig || oxos_ticks % 250 == 0) && oxos_line_len == 0) {
            int n = snprintf(oxos_out, sizeof oxos_out,
                             "\xfc" "3v3=%d lreset=%d d0=%d ior=%lu/%04lx iow=%lu/%04lx memw=%lu/%08lx memr=%lu/%08lx tr=%lu/%lu rst=%lu/%lu pwr=%lu last-iow",
                             gpio_get(LPC_ON), gpio_get(LPC_RESET), gpio_get(GPIO_D0),
                             lpc_cycle_count[0], lpc_last_address[0], lpc_cycle_count[1], lpc_last_address[1],
                             lpc_cycle_count[2], lpc_last_address[2], lpc_cycle_count[3], lpc_last_address[3], lpc_trace_n, oxos_trace_sent, oxos_resets_on, oxos_resets_off, oxos_powerups);
            for (uint32_t k = lpc_iow_n > 8 ? lpc_iow_n - 8 : 0; k < lpc_iow_n && n < (int)sizeof oxos_out - 12; k++)
                n += snprintf(oxos_out + n, sizeof oxos_out - n, " %04lx=%02lx", lpc_iow_ring[k % 16] >> 8,
                              lpc_iow_ring[k % 16] & 0xFF);
            oxos_out[n++] = '\n';
            __dmb();
            oxos_line_len = n < (int)sizeof oxos_out ? n : (int)sizeof oxos_out - 1;
            oxos_last_sig = sig;
        }
    }
    return true;
}

// The USB pump (core 1, uart_16550.c): a byte from the PC. 0xFD 'P' presses the power button, wherever it is in the stream: queued bytes the Xbox has
// not read, or a GDB stub reading every byte, can no longer hold it back.
bool uart_16550_host_byte(uint8_t byte)
{
    if (oxos_command) {
        oxos_command = false;
        if (byte == 'P' && !oxos_pressing) {
            gpio_put(OXOS_POWER_PIN, OXOS_POWER_PRESSED);
            oxos_release = make_timeout_time_ms(OXOS_POWER_PRESS_MS);
            __dmb();
            oxos_pressing = true;
        }
        return true;
    }
    if (byte == 0xFD) {
        oxos_command = true;
        return true;
    }
    return false;
}

// The USB pump (core 1): POST codes, then a waiting status line, each record whole (a status line is never cut by COM1 bytes, so the PC can take
// it out of the stream and leave COM1's bytes as they were).
void uart_16550_idle_writes(void)
{
    bool wrote = false;
    while (oxos_post_tail != oxos_post_head && tud_cdc_write_available() >= 2) {
        uint8_t rec[2] = {0xFE, oxos_post_q[oxos_post_tail % sizeof oxos_post_q]};
        tud_cdc_write(rec, 2);
        oxos_post_tail++;
        wrote = true;
    }
    int len = oxos_line_len;
    if (len && (int)tud_cdc_write_available() >= len) {
        __dmb();
        tud_cdc_write(oxos_out, len);
        oxos_line_len = 0;
        wrote = true;
    }
    if (wrote)
        tud_cdc_write_flush();
}

static void oxos_debug_init(void)
{
    gpio_init(OXOS_POWER_PIN);
    gpio_put(OXOS_POWER_PIN, OXOS_POWER_IDLE);
    gpio_set_dir(OXOS_POWER_PIN, GPIO_OUT);
    if (OXOS_POWER_ACTIVE_LOW)
        gpio_pull_up(OXOS_POWER_PIN);
    else
        gpio_pull_down(OXOS_POWER_PIN);
    lpc_interface_add_io_handler(0x0080, 0xFFFF, post_read, post_write);
    add_repeating_timer_ms(20, oxos_tick, NULL, &oxos_timer);
}

// Power-up (LPC 3.3V rising): start a new trace of the first memory reads.
static void oxos_powerup(void)
{
    oxos_powerups++;
    lpc_odd_n = 0;
    oxos_odd_sent = 0;
    lpc_trace_n = 0;
    oxos_trace_sent = 0;
}

static void oxos_reset_on(void) { oxos_resets_on++; }
static void oxos_reset_off(void) { oxos_resets_off++; }

MODXO_TASK oxos_debug_hdlr = {
    .init = oxos_debug_init,
    .powerup = oxos_powerup,
    .lpc_reset_on = oxos_reset_on,
    .lpc_reset_off = oxos_reset_off,
};
