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
#include <stddef.h>
#include "arisr_host.h"
#include "arisr_region.h"
#include "arisr_store.h"
#include "arisr_radio.h"

#ifndef ARISR_FW_VERSION
#define ARISR_FW_VERSION "0.0.0"                               /* the Makefile of the board sets it */
#endif

enum { LINK_UART, LINK_SPI, LINKS };
enum { LED_STATUS, LED_TX, LED_RX };

typedef struct {
    radio_bus_t  bus;
    store_flash_t flash;
    uint8_t  n_radios;                                         /* sockets that may hold a radio */
    uint8_t  board_id;                                         /* 1 = STM32F103 prototype, 4 = STM32F411 module, 5 = nRF52840 (RAK4631), 6 = ESP32-S3 (Heltec V3) */
    uint32_t (*millis)(void *ctx);
    bool     (*dio0)(void *ctx, int radio);                    /* level of the interrupt pin: DIO0 of an SX127x, DIO1 of an SX126x */
    size_t   (*link_space)(void *ctx, int link);               /* free bytes in the transmit ring */
    void     (*link_write)(void *ctx, int link, const uint8_t *d, size_t n);
    void     (*link_send)(void *ctx, int link);                /* optional: what was written is a whole frame, and can go */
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
    uint8_t  next_net, has_admin;                              /* next_net: 1 + network that has a next key, 0 = none */
    uint8_t  next_key[16], admin_key[16];
    uint32_t serial[2];                                        /* of the last order obeyed */
    uint8_t  radio;                                            /* 0 = LoRa, 1 = FSK at 50 kbit/s */
    uint8_t  radio_b, region_b, sf_b;                          /* of the second radio: 0 = like the first, or 1 + value; SF as it is */
} app_config_t;
#define APP_CONFIG_V1 offsetof(app_config_t, next_net)         /* size stored by the firmware 2.0 */

typedef struct {
    const board_t *b;
    void *ctx;
    app_config_t cfg, edit;                                    /* running, and being edited by the host */
    store_t  store;
    radio_t radio[2];
    arisr_link_t link_b;                                       /* how the second radio talks, if there is one */
    arisr_node_t node;
    ahi_parser_t in;
    radio_packet_t pkt;
    uint8_t  mac[6];
    uint32_t rng, next_poll, led_off[3], blink;
    int      link, in_link;
    int8_t   tx_radio;                                         /* the one that the node waits for, -1 = none */
    bool     running, monitor;
    uint32_t in_at;                                            /* when the last byte of the host arrived */
    uint32_t counter_floor;
    struct { uint32_t due, since, last; bool sending, trouble; } care[2];    /* of each radio: time limit of its transmission, and since when it refuses to work */
    uint32_t retry_at;                                         /* no radio: when to look for it again */
    struct { uint8_t len, from[6], buf[48]; } admin;           /* orders */
    uint8_t  admin_net;                                        /* received, waiting for app_poll() */
    struct { bool on; uint8_t mac[6], key[16]; uint64_t serial; } order;    /* sent, waiting for the answer */
    uint8_t  key_changed;                                      /* 1 + network that has moved to its next key */
    uint32_t reboot_at, lost;                                  /* lost: reports the host was too slow for */
} app_t;

void app_init(app_t *a, const board_t *b, void *ctx);
void app_host_byte(app_t *a, int link, uint8_t byte);          /* from the main loop, not from an ISR */
void app_button(app_t *a);                                     /* broadcasts a test message */
/** Returns true if there is nothing to do until the next interrupt or millisecond. */
bool app_poll(app_t *a);
#endif
