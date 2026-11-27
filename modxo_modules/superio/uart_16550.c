/*
SPDX short identifier: BSD-2-Clause
BSD 2-Clause License

Copyright (c) 2024, Shalx <Alejandro L. Huitron shalxmva@gmail.com>

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this
   list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice,
   this list of conditions and the following disclaimer in the documentation
   and/or other materials provided with the distribution.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/irq.h"
#include "hardware/sync.h"
#include "pico/multicore.h"
#include "hardware/structs/bus_ctrl.h"

#include <modxo.h>
#include <modxo/lpc_interface.h>
#include "tusb.h"

// The emulated UART and the USB serial port meet in two ring buffers. The LPC side (the PIO interrupt on core 0, while the Xbox waits in its I/O cycle)
// only touches the rings; every TinyUSB call is made by uart_16550_pump() on core 1, which also runs tud_task(): TinyUSB is never entered from two contexts.
// Single producer, single consumer each: the rx ring is filled by the pump and read by the Xbox; the tx ring is filled by the Xbox and drained by the pump.
#define UART_RX_RING 512  // bytes from the PC the Xbox has not read yet (more are dropped: a kernel that does not read must not stall the PC)
#define UART_TX_RING 1024 // bytes from the Xbox not yet handed to USB

static volatile uint8_t rx_ring[UART_RX_RING];
static volatile uint32_t rx_head, rx_tail; // head: the pump; tail: the Xbox's RBR reads
static volatile uint8_t tx_ring[UART_TX_RING];
static volatile uint32_t tx_head, tx_tail; // head: the Xbox's THR writes; tail: the pump
static volatile bool flush_request;        // the UART was set up again (SuperIO, power-up): the pump drops what is queued both ways
static volatile bool usb_tx_idle = true;   // the USB send buffer is empty (LSR bit 6)
volatile uint32_t uart_16550_rx_dropped;   // bytes from the PC dropped with the rx ring full

uint8_t ien = 0;     // 0x3F9 - Interrupt Enable register
uint8_t iir = 0;     // 0x3FA - Interrupt Ident register
uint8_t lcr = 0;     // 0x3FB - Line Control register
uint8_t mcr = 0;     // 0x3FC - Modem Control register
uint8_t msr = 0;     // 0x3FE - Moden Status register
uint8_t scratch = 0; // 0x3FF - arbitrary scratch register

// Hooks for a module that shares the USB serial port (oxos_debug): a byte from the PC it takes for itself, and its own records, written by the pump
// between UART bytes.
bool __attribute__((weak)) uart_16550_host_byte(uint8_t byte)
{
    (void)byte;
    return false;
}

void __attribute__((weak)) uart_16550_idle_writes(void)
{
}

static void uart_16550_port_write(uint16_t address, uint8_t *data)
{
    if (!tud_cdc_connected())
        return;
    switch (address) {
    case 0x3F8:
        if (lcr & 0x80)
            break; // the divisor latch: not data
        if (tx_head - tx_tail < UART_TX_RING) {
            tx_ring[tx_head % UART_TX_RING] = *data;
            __dmb();
            tx_head++;
        }
        break;
    case 0x3F9: ien = *data; break;
    case 0x3FA: iir = *data; break;
    case 0x3FB: lcr = *data; break;
    case 0x3FC: mcr = *data; break;
    case 0x3FF: scratch = *data; break;
    }
}

static void uart_16550_port_read(uint16_t address, uint8_t *data)
{
    if (!tud_cdc_connected()) {
        *data = address == 0x3FD ? 0xff : 0; // 0xff: prevents potential busy-wait infinite loop in kernel
        return;
    }
    switch (address) {
    case 0x3F8:
        if (lcr & 0x80) {
            *data = 1;
        } else if (rx_head != rx_tail) {
            *data = rx_ring[rx_tail % UART_RX_RING];
            __dmb();
            rx_tail++;
        } else {
            *data = 0;
        }
        break;
    case 0x3FD:
        *data = (rx_head != rx_tail ? 0x01 : 0) | (tx_head - tx_tail < UART_TX_RING ? 0x20 : 0) | (tx_head == tx_tail && usb_tx_idle ? 0x40 : 0);
        break;
    case 0x3F9: *data = ien; break;
    case 0x3FA: *data = iir; break;
    case 0x3FB: *data = lcr; break;
    case 0x3FC: *data = mcr; break;
    case 0x3FE: *data = msr; break;
    case 0x3FF: *data = scratch; break;
    }
}

// Core 1, in its loop: USB to the rx ring (through the sharing module's filter), the tx ring to USB, then the sharing module's records.
void uart_16550_pump(void)
{
    if (flush_request) {
        flush_request = false;
        tx_tail = tx_head;
        if (tud_cdc_connected()) {
            tud_cdc_write_clear();
            tud_cdc_read_flush();
        }
    }
    if (!tud_cdc_connected())
        return;
    uint8_t buf[64];
    uint32_t n;
    while ((n = tud_cdc_available()) > 0) {
        n = tud_cdc_read(buf, n < sizeof buf ? n : sizeof buf);
        for (uint32_t i = 0; i < n; i++) {
            if (uart_16550_host_byte(buf[i]))
                continue;
            if (rx_head - rx_tail < UART_RX_RING) {
                rx_ring[rx_head % UART_RX_RING] = buf[i];
                __dmb();
                rx_head++;
            } else {
                uart_16550_rx_dropped++;
            }
        }
    }
    bool wrote = false;
    while (tx_head != tx_tail) {
        uint32_t room = tud_cdc_write_available();
        if (!room)
            break;
        uint32_t count = 0;
        while (count < room && count < sizeof buf && tx_tail + count != tx_head) {
            buf[count] = tx_ring[(tx_tail + count) % UART_TX_RING];
            count++;
        }
        tud_cdc_write(buf, count);
        tx_tail += count;
        wrote = true;
    }
    if (wrote)
        tud_cdc_write_flush();
    uart_16550_idle_writes();
    usb_tx_idle = tud_cdc_write_available() == CFG_TUD_CDC_TX_BUFSIZE;
}

static void powerup(void)
{
    rx_tail = rx_head; // the Xbox's side drops what it has not read; the pump does the rest
    flush_request = true;
}

static void uart_16550_init(void)
{
    lpc_interface_add_io_handler(0x03F8, 0xFFF8, uart_16550_port_read, uart_16550_port_write); // 16550 Uart port emulation
}

MODXO_TASK uart_16550_hdlr = {
    .init = uart_16550_init,
    .powerup = powerup,
};