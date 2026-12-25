/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
/* Only for the emulator: each order is a byte to UART1, and emulation/esp32s3.py answers as the pins of an SX1262 would */
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "hal/uart_ll.h"
#include "wires.h"

static uart_dev_t *const U = UART_LL_GET_HW(1);

static void put(uint8_t b)
{
    while (!uart_ll_get_txfifo_len(U)) { }
    uart_ll_write_txfifo(U, &b, 1);
}
static uint8_t get(void)
{
    uint8_t b;
    while (!uart_ll_get_rxfifo_len(U)) { }
    uart_ll_read_rxfifo(U, &b, 1);
    return b;
}

void wires_init(void)
{
    const uart_config_t c = { .baud_rate = 3000000, .data_bits = UART_DATA_8_BITS, .stop_bits = UART_STOP_BITS_1, .source_clk = UART_SCLK_DEFAULT };
    ESP_ERROR_CHECK(uart_driver_install(1, 256, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(1, &c));
    uart_disable_rx_intr(1);                                   /* read here, without the driver */
}

void wires_select(bool on) { put(on ? 'S' : 's'); }
void wires_reset(bool on)  { put(on ? 'R' : 'r'); }
uint8_t wires_xfer(uint8_t out) { put('X'); put(out); return get(); }
bool wires_busy(void) { put('B'); return get(); }
bool wires_dio1(void) { put('D'); return get(); }
