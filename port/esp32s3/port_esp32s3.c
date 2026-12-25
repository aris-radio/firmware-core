/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
/**
 * @file port_esp32s3.c
 * @brief board_t for the Heltec WiFi LoRa 32 V3 (ESP32-S3 with an SX1262), on ESP-IDF 5. The radio is in wires.h.
 *
 * Host: UART0, 115200 baud, which on this board is its own USB connector. Everything runs in one task; WiFi and Bluetooth stay off.
 */
#include <string.h>
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_efuse.h"
#include "esp_efuse_table.h"
#include "esp_mac.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "arisr_app.h"
#include "wires.h"

#define BOARD_ID 6
enum { HOST_TX = 43, HOST_RX = 44, LED = 35, BUTTON = 0 };

#define STORE_PAGE 4096u                                       /* a sector. The partition "aris" has two */
#define TX_RING (AHI_FRAME(AHI_MAX) + 64)
#define RX_RING 4096
static uint8_t tx[TX_RING];
static size_t tx_in, tx_out, tx_new;                           /* tx_new: written, but its frame is not complete */
static const esp_partition_t *store;
static app_t app;

/* What fits in the FIFO of the UART goes out now. It never waits */
static void tx_pump(void)
{
    while (tx_out != tx_in) {
        size_t n = (tx_in > tx_out ? tx_in : TX_RING) - tx_out;
        int sent = uart_tx_chars(UART_NUM_0, (const char *)tx + tx_out, n);
        if (sent <= 0) return;
        tx_out = (tx_out + (size_t)sent) % TX_RING;
    }
}

/* ---- board_t ---- */

static void b_select(void *c, int r, bool on) { (void)c; (void)r; wires_select(on); }
static uint8_t b_xfer(void *c, uint8_t v)     { (void)c; return wires_xfer(v); }
static void b_reset(void *c, int r, bool on)  { (void)c; (void)r; wires_reset(on); }
static bool b_dio0(void *c, int r)            { (void)c; (void)r; return wires_dio1(); }
static bool b_busy(void *c, int r)            { (void)c; (void)r; return wires_busy(); }
static uint32_t b_millis(void *c)             { (void)c; return (uint32_t)(esp_timer_get_time() / 1000); }

static void b_delay(void *c, uint32_t t)
{
    for (int64_t end = esp_timer_get_time() + t * 1000; esp_timer_get_time() < end; ) { tx_pump(); vTaskDelay(1); }
}

static void b_read(void *c, int p, uint32_t o, void *d, uint32_t n)
{
    (void)c;
    if (esp_partition_read(store, (uint32_t)p * STORE_PAGE + o, d, n) != ESP_OK) memset(d, 0xFF, n);
}
static bool b_erase(void *c, int p) { (void)c; return esp_partition_erase_range(store, (uint32_t)p * STORE_PAGE, STORE_PAGE) == ESP_OK; }
static bool b_write(void *c, int p, uint32_t o, const void *src, uint32_t n)
{
    (void)c;
    return esp_partition_write(store, (uint32_t)p * STORE_PAGE + o, src, n) == ESP_OK;
}

/* The other link of app_t, an SPI slave, is not on this board: what goes to it is lost */
static size_t b_space(void *c, int l) { (void)c; return l == LINK_UART ? (tx_out + TX_RING - tx_new - 1) % TX_RING : TX_RING; }
static void b_link_write(void *c, int l, const uint8_t *d, size_t n)
{
    (void)c;
    if (l != LINK_UART) return;
    while (n--) { tx[tx_new] = *d++; tx_new = (tx_new + 1) % TX_RING; }
}
static void b_link_send(void *c, int l) { (void)c; (void)l; tx_in = tx_new; tx_pump(); }

static void b_led(void *c, int led, bool on) { (void)c; if (led == LED_STATUS) gpio_set_level(LED, on); }
static void b_reboot(void *c) { (void)c; esp_restart(); }

static void b_uid(void *c, uint8_t uid[12])                    /* the MAC address of the factory, and 6 of the 16 random bytes of the chip */
{
    (void)c;
    memset(uid, 0, 12);
    esp_efuse_mac_get_default(uid);
    esp_efuse_read_field_blob(ESP_EFUSE_OPTIONAL_UNIQUE_ID, uid + 6, 48);
}

static const board_t board = {
    .bus = { b_select, b_xfer, b_reset, b_delay, b_busy }, .flash = { STORE_PAGE, b_read, b_erase, b_write },
    .n_radios = 1, .board_id = BOARD_ID, .millis = b_millis, .dio0 = b_dio0, .link_space = b_space,
    .link_write = b_link_write, .link_send = b_link_send, .led = b_led, .reboot = b_reboot, .uid = b_uid
};

void app_main(void)
{
    static uint8_t in[256];
    const uart_config_t host = { .baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .stop_bits = UART_STOP_BITS_1, .source_clk = UART_SCLK_DEFAULT };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, RX_RING, 0, 0, NULL, ESP_INTR_FLAG_IRAM));      /* it receives while the flash is erased */
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_0, &host));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_0, HOST_TX, HOST_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    const gpio_config_t led = { .pin_bit_mask = 1ull << LED, .mode = GPIO_MODE_OUTPUT };
    const gpio_config_t button = { .pin_bit_mask = 1ull << BUTTON, .mode = GPIO_MODE_INPUT, .pull_up_en = 1 };
    gpio_config(&led);
    gpio_config(&button);
    wires_init();

    store = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "aris");
    ESP_ERROR_CHECK(store ? ESP_OK : ESP_ERR_NOT_FOUND);
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));                   /* its time, and that it restarts the chip: sdkconfig.defaults */
    app_init(&app, &board, NULL);

    uint32_t pressed = 0;
    bool sent = true;                                          /* ignores a button held during start-up */
    for (bool idle = false; ; ) {
        esp_task_wdt_reset();
        tx_pump();
        int n = uart_read_bytes(UART_NUM_0, in, idle ? 1 : sizeof in, idle ? 1 : 0);           /* idle: sleeps up to 1 ms, or until a byte */
        for (int i = 0; i < n; i++) app_host_byte(&app, LINK_UART, in[i]);
        if (gpio_get_level(BUTTON)) { pressed = b_millis(NULL); sent = false; }
        else if (!sent && b_millis(NULL) - pressed > 30) { sent = true; app_button(&app); }
        idle = app_poll(&app);
    }
}
