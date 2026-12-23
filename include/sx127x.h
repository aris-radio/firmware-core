/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
/**
 * @file sx127x.h
 * @brief Semtech SX1276/77/78/79 driver, LoRa and FSK, independent of the MCU.
 */
#ifndef SX127X_H
#define SX127X_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ARISR_SYNC_WORD 0xA5        /* thesis 5.1: isolates ARISR from LoRaWAN (0x34) and private networks (0x12) */

typedef struct {
    void    (*select)(void *ctx, int radio, bool on);        /* NSS, on = low */
    uint8_t (*xfer)(void *ctx, uint8_t out);                 /* SPI mode 0, MSB first, <= 10 MHz */
    void    (*reset)(void *ctx, int radio, bool asserted);   /* NRESET: asserted = low, released = floating or high */
    void    (*delay_ms)(void *ctx, uint32_t ms);
} sx127x_bus_t;

typedef struct {
    uint32_t freq_hz, bw_hz;        /* 125000, 250000 or 500000 */
    uint8_t  sf, cr;                /* 7..12, 5..8 */
    int8_t   power_dbm;             /* 2..20 on PA_BOOST */
    uint8_t  sync;
    bool     fsk;                   /* 2-GFSK at 50 kbit/s instead of LoRa: bw_hz, sf, cr and sync are not used */
} sx127x_cfg_t;

typedef struct {
    const sx127x_bus_t *bus;
    void *ctx;
    int   index;
    bool  present, transmitting;
    sx127x_cfg_t cfg;
    /* FSK: the FIFO holds 64 bytes and a chunk up to 255, so it is filled and emptied on the way */
    bool     synced;
    int16_t  rssi;
    uint16_t at, total;             /* bytes done and to do, with the length in front */
    uint8_t  buf[256];
} sx127x_t;

typedef enum { SX_NONE, SX_TX_DONE, SX_RX_DONE, SX_RX_CORRUPT } sx127x_event_t;
typedef struct { uint8_t data[256]; uint8_t len; int8_t snr; int16_t rssi; } sx127x_packet_t;

/** Resets, identifies and configures the chip, and leaves it receiving. false = no chip answers. */
bool sx127x_init(sx127x_t *r, const sx127x_bus_t *bus, void *ctx, int index, const sx127x_cfg_t *cfg);
bool sx127x_send(sx127x_t *r, const uint8_t *data, size_t len);
/** To be called when DIO0 is high; with FSK, also every 4 ms or less (sx127x_streaming). Goes back to reception after a transmission. */
sx127x_event_t sx127x_service(sx127x_t *r, sx127x_packet_t *p);
static inline bool sx127x_streaming(const sx127x_t *r) { return r->present && r->cfg.fsk; }
/** A reception is in progress or channel activity is detected. Takes about two symbols. */
bool sx127x_busy(sx127x_t *r);
void sx127x_sleep(sx127x_t *r);
uint8_t sx127x_read(sx127x_t *r, uint8_t reg);
void sx127x_write(sx127x_t *r, uint8_t reg, uint8_t value);
#endif
