/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
/**
 * @file arisr_host.h
 * @brief ARISR Host Interface (AHI): what a PC or another MCU says to the module.
 *
 * The same framing runs over USB-serial and over SPI. SPI is used as two independent
 * byte streams: the module sends 0x00 while it has nothing to say and raises IRQ when it has.
 *
 *   0xA5  length(2, big endian: type + payload)  type(1)  payload  CRC16(2: length..payload)
 */
#ifndef ARISR_HOST_H
#define ARISR_HOST_H
#include "arisr_node.h"

#define AHI_SOF      0xA5
#define AHI_HEADROOM 64
#define AHI_MAX      (ARISR_MAX_MSG + AHI_HEADROOM)

enum {
    /* host -> module                                     answer */
    AHI_INFO         = 0x01,  /* -                         AHI_INFO|0x80: see README */
    AHI_SET_CONFIG   = 0x02,  /* { id(1) len(1) value }... AHI_OK or AHI_ERROR; takes effect after AHI_SAVE */
    AHI_SAVE         = 0x03,  /* -                         AHI_OK, then the module reboots */
    AHI_GET_CONFIG   = 0x04,  /* -                         same items as SET, keys are never returned */
    AHI_SEND         = 0x10,  /* flags net n dest(6)*n data        handle(2) */
    AHI_SEND_COURIER = 0x11,  /* net dst_net(4) dest(6) data       handle(2) */
    AHI_SET_KEY      = 0x12,  /* mac(6) admin_key(16) serial(6) net key(16)   handle(2), then AHI_KEY_RESULT. Gives the next key
                                 of the network to that module, by radio; with its own MAC, to this one (handle FFFF). serial
                                 must grow: milliseconds since 1970 */
    AHI_USE_KEY      = 0x13,  /* net                       AHI_OK. Uses it: the modules that have it follow */
    AHI_PEERS        = 0x20,  /* -                         { net flags role metric snr rssi(2) srtt(2) mac(6) next(6) lat(4) lon(4) }... */
    AHI_STATS        = 0x21,  /* -                         arisr_stats_t as big endian uint32 */
    AHI_MONITOR      = 0x30,  /* on(1): report every chunk */
    /* module -> host, unsolicited */
    AHI_MESSAGE      = 0xC0,  /* net flags hops origin_net(4) origin(6) dest(6) data */
    AHI_RESULT       = 0xC1,  /* handle(2) ok(1) */
    AHI_PEER         = 0xC2,  /* net mac(6) reachable(1) metric(1) */
    AHI_CHUNK        = 0xC3,  /* direction(1: 0 rx, 1 tx) radio(1) rssi(2) snr(1) raw */
    AHI_READY        = 0xC4,  /* state(1): sent once after every boot */
    AHI_TYPED        = 0xC6,  /* as AHI_MESSAGE, with type(2) before the data. To send one, flag 8 and type(2) data */
    AHI_KEY_RESULT   = 0xC5,  /* mac(6) ARISR_ERR(1), 0 = that module has stored the key */
    AHI_OK           = 0xF0,  /* type of the request */
    AHI_ERROR        = 0xF1   /* type of the request, ARISR_ERR(1) */
};

enum { CFG_ROLE = 1, CFG_RELAY, CFG_LEGACY, CFG_REGION, CFG_SF, CFG_POWER, CFG_HELLO_S, CFG_POSITION, CFG_MAC,
       CFG_NET_A, CFG_NET_B,          /* id(4) [key(16)]; without key = public; length 0 = remove */
       CFG_FREQ_A, CFG_FREQ_B,        /* Hz(4), 0 = the one of the region */
       CFG_COUNTER, CFG_ADMIN, CFG_RADIO,
       CFG_RADIO_B, CFG_REGION_B, CFG_SF_B };
    /* RADIO_B, REGION_B, SF_B: as RADIO, REGION and SF, for the second radio, which carries network B. Length 0 = like the first.
                                         CFG_RADIO: 0 = LoRa, 1 = FSK at 50 kbit/s (not in US915 and AU915).
                                         CFG_ADMIN: key(16) to obey orders by radio, length 0 = none; read back as 0 or 1.
                                         CFG_COUNTER: minimum frame counter(4), write only. The host sends 4 x the seconds since
                                         2026-01-01: even if the flash was wiped no counter is used twice with a key */

typedef struct { uint8_t state, type; uint16_t len, at; uint8_t head[3], crc[2]; bool too_long; uint8_t buf[AHI_MAX]; } ahi_parser_t;

/** Feeds one byte. true = a valid frame is in p->type, p->buf, p->len. */
bool ahi_feed(ahi_parser_t *p, uint8_t byte);
/** Bytes needed by a frame with this payload. */
#define AHI_FRAME(len) ((size_t)(len) + 6)
#endif
