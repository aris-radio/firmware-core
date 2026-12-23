/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
/**
 * @file arisr_radio.h
 * @brief One interface for every radio chip. radio_init() finds out which one is connected.
 */
#ifndef ARISR_RADIO_H
#define ARISR_RADIO_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ARISR_SYNC_WORD 0xA5        /* thesis 5.1: isolates ARISR from LoRaWAN (0x34) and private networks (0x12) */
#define FSK_NOISE       (-116)      /* dBm in 167 kHz with a noise figure of 6 dB */

typedef struct {
    void    (*select)(void *ctx, int radio, bool on);        /* NSS, on = low */
    uint8_t (*xfer)(void *ctx, uint8_t out);                 /* SPI mode 0, MSB first, <= 10 MHz */
    void    (*reset)(void *ctx, int radio, bool asserted);   /* NRESET: asserted = low, released = floating or high */
    void    (*delay_ms)(void *ctx, uint32_t ms);
    bool    (*busy)(void *ctx, int radio);                   /* BUSY of an SX126x; must read true if no wire is there. NULL = the board has none */
} radio_bus_t;

typedef struct {
    uint32_t freq_hz, bw_hz;        /* 125000, 250000 or 500000 */
    uint8_t  sf, cr;                /* 7..12, 5..8 */
    int8_t   power_dbm;             /* 2..20 */
    uint8_t  sync;
    bool     often;                 /* may transmit more than 1 % of the time: an SX127x does not stand 20 dBm then */
    bool     fsk;                   /* 2-GFSK at 50 kbit/s instead of LoRa: bw_hz, sf, cr and sync are not used */
} radio_cfg_t;

typedef enum { CHIP_NONE, CHIP_SX127X, CHIP_SX126X } radio_chip_t;

typedef struct {
    const radio_bus_t *bus;
    void *ctx;
    int   index;
    radio_chip_t chip;
    bool  present, transmitting;
    radio_cfg_t cfg;
    /* SX127x with FSK: the FIFO holds 64 bytes and a chunk up to 255, so it is filled and emptied on the way */
    bool     synced;
    int16_t  rssi;
    uint16_t at, total;             /* bytes done and to do, with the length in front */
    uint8_t  buf[256];
} radio_t;

typedef enum { RADIO_NONE, RADIO_TX_DONE, RADIO_RX_DONE, RADIO_RX_CORRUPT } radio_event_t;
typedef struct { uint8_t data[256]; uint8_t len; int8_t snr; int16_t rssi; } radio_packet_t;

/** Resets, identifies and configures the chip, and leaves it receiving. false = no chip answers. */
bool radio_init(radio_t *r, const radio_bus_t *bus, void *ctx, int index, const radio_cfg_t *cfg);
bool radio_send(radio_t *r, const uint8_t *data, size_t len);
/** To be called when the interrupt pin is high (DIO0 of an SX127x, DIO1 of an SX126x), and every 4 ms or less if
 *  radio_streaming(). Goes back to reception after a transmission. */
radio_event_t radio_service(radio_t *r, radio_packet_t *p);
static inline bool radio_streaming(const radio_t *r) { return r->present && r->cfg.fsk && r->chip == CHIP_SX127X; }
/** A reception is in progress or channel activity is detected. Takes a few symbols. */
bool radio_busy(radio_t *r);
void radio_sleep(radio_t *r);

/** What a chip driver provides. init() runs just after a reset. */
typedef struct {
    bool          (*init)(radio_t *r);
    bool          (*send)(radio_t *r, const uint8_t *data, size_t len);
    radio_event_t (*service)(radio_t *r, radio_packet_t *p);
    bool          (*busy)(radio_t *r);
    void          (*sleep)(radio_t *r);
} radio_driver_t;
extern const radio_driver_t sx127x_driver, sx126x_driver;
#endif
