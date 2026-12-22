/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
/**
 * @file arisr_app.h
 * @brief The module: protocol + radios + host interface + configuration. One port = one board_t.
 */
#ifndef ARISR_APP_H
#define ARISR_APP_H
#include "arisr_host.h"
#include "arisr_region.h"
#include "arisr_store.h"
#include "sx127x.h"

#define ARISR_FW_VERSION "2.0.0"

enum { LINK_UART, LINK_SPI, LINKS };
enum { LED_STATUS, LED_TX, LED_RX };

typedef struct {
    sx127x_bus_t  bus;
    store_flash_t flash;
    uint8_t  n_radios;                                         /* sockets that may hold a radio */
    uint8_t  board_id;                                         /* 1 = STM32F103 prototype, 4 = STM32F411 module */
    uint32_t (*millis)(void *ctx);
    bool     (*dio0)(void *ctx, int radio);                    /* level of the pin */
    size_t   (*link_space)(void *ctx, int link);               /* free bytes in the transmit ring */
    void     (*link_write)(void *ctx, int link, const uint8_t *d, size_t n);
    void     (*led)(void *ctx, int led, bool on);
    void     (*reboot)(void *ctx);
    void     (*uid)(void *ctx, uint8_t uid[12]);
} board_t;

typedef struct {                                               /* stored as is: only append fields */
    uint8_t  version, role, relay, legacy, region, sf;
    int8_t   power;
    uint8_t  n_nets, has_mac, net_public[2], reserved;
    uint8_t  mac[6], net_id[2][4], net_key[2][16];
    uint16_t hello_s;
    int32_t  lat_e7, lon_e7;
    uint32_t freq[2];
} app_config_t;

typedef struct {
    const board_t *b;
    void *ctx;
    app_config_t cfg, edit;                                    /* running, and being edited by the host */
    store_t  store;
    sx127x_t radio[2];
    arisr_node_t node;
    ahi_parser_t in;
    sx127x_packet_t pkt;
    uint8_t  mac[6];
    uint32_t rng, next_poll, led_off[3], blink;
    int      link, in_link;
    int8_t   tx_radio;
    bool     running, monitor;
    uint32_t in_at;                                            /* when the last byte of the host arrived */
    uint32_t counter_floor, tx_deadline;
    uint32_t reboot_at, lost;                                  /* lost: reports the host was too slow for */
} app_t;

void app_init(app_t *a, const board_t *b, void *ctx);
void app_host_byte(app_t *a, int link, uint8_t byte);          /* from the main loop, not from an ISR */
void app_button(app_t *a);                                     /* broadcasts a test message */
/** Returns true if there is nothing to do until the next interrupt or millisecond. */
bool app_poll(app_t *a);
#endif
