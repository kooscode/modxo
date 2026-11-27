/*
SPDX short identifier: BSD-2-Clause
BSD 2-Clause License

Copyright (c) 2024, Shalx <Alejandro L. Huitron shalxmva@gmail.com>
*/
#pragma once

#include <modxo.h>
extern MODXO_TASK uart_16550_hdlr;
void uart_16550_pump(void); // core 1: every TinyUSB call for the serial port (and tud_task's caller runs it right after)

