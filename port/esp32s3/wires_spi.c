/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
/* Heltec WiFi LoRa 32 V3: the SX1262 is on SPI2 */
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "wires.h"

enum { NSS = 8, SCK = 9, MOSI = 10, MISO = 11, NRST = 12, BUSY = 13, DIO1 = 14 };
static spi_device_handle_t spi;

void wires_init(void)
{
    gpio_set_level(NSS, 1);
    gpio_set_level(NRST, 1);
    const gpio_config_t nss  = { .pin_bit_mask = 1ull << NSS, .mode = GPIO_MODE_OUTPUT };
    const gpio_config_t nrst = { .pin_bit_mask = 1ull << NRST, .mode = GPIO_MODE_OUTPUT_OD, .pull_up_en = 1 };
    const gpio_config_t busy = { .pin_bit_mask = 1ull << BUSY, .mode = GPIO_MODE_INPUT, .pull_up_en = 1 };     /* no radio = always busy */
    const gpio_config_t dio1 = { .pin_bit_mask = 1ull << DIO1, .mode = GPIO_MODE_INPUT, .pull_down_en = 1 };
    gpio_config(&nss); gpio_config(&nrst); gpio_config(&busy); gpio_config(&dio1);

    const spi_bus_config_t bus = { .mosi_io_num = MOSI, .miso_io_num = MISO, .sclk_io_num = SCK, .quadwp_io_num = -1, .quadhd_io_num = -1 };
    const spi_device_interface_config_t dev = { .clock_speed_hz = 8000000, .mode = 0, .spics_io_num = -1, .queue_size = 1 };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED));
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &dev, &spi));
    ESP_ERROR_CHECK(spi_device_acquire_bus(spi, portMAX_DELAY));                /* nobody else uses it: each byte is quicker */
}

uint8_t wires_xfer(uint8_t out)
{
    spi_transaction_t t = { .flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA, .length = 8, .tx_data = { out } };
    return spi_device_polling_transmit(spi, &t) == ESP_OK ? t.rx_data[0] : 0xFF;
}

void wires_select(bool on) { gpio_set_level(NSS, !on); }
void wires_reset(bool on)  { gpio_set_level(NRST, !on); }
bool wires_busy(void)      { return gpio_get_level(BUSY); }
bool wires_dio1(void)      { return gpio_get_level(DIO1); }
