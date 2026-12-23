/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include <string.h>
#include "sx127x.h"

enum {
    R_FIFO = 0x00, R_OP_MODE = 0x01, R_FRF = 0x06, R_PA_CONFIG = 0x09, R_OCP = 0x0B, R_LNA = 0x0C, R_FIFO_PTR = 0x0D,
    R_FIFO_TX = 0x0E, R_FIFO_RX = 0x0F, R_FIFO_CUR = 0x10, R_IRQ = 0x12, R_RX_BYTES = 0x13, R_MODEM_STAT = 0x18,
    R_PKT_SNR = 0x19, R_PKT_RSSI = 0x1A, R_MODEM1 = 0x1D, R_MODEM2 = 0x1E, R_PREAMBLE = 0x20, R_LENGTH = 0x22,
    R_MODEM3 = 0x26, R_IF_FREQ2 = 0x2F, R_IF_FREQ1 = 0x30, R_DETECT_OPT = 0x31, R_HIGH_BW1 = 0x36, R_DETECT_THR = 0x37,
    R_SYNC = 0x39, R_HIGH_BW2 = 0x3A, R_DIO_MAP1 = 0x40, R_VERSION = 0x42, R_PA_DAC = 0x4D
};
enum { M_SLEEP = 0x80, M_STDBY = 0x81, M_TX = 0x83, M_RX = 0x85, M_CAD = 0x87, M_LOWFREQ = 0x08 };
enum { I_CAD_DETECTED = 0x01, I_CAD_DONE = 0x04, I_TX_DONE = 0x08, I_CRC_ERROR = 0x20, I_RX_DONE = 0x40 };

/* The same addresses mean something else in FSK (datasheet, table 41) */
enum {
    F_BITRATE = 0x02, F_FDEV = 0x04, F_PA_RAMP = 0x0A, F_RX_CONFIG = 0x0D, F_RSSI_CONFIG = 0x0E, F_RSSI = 0x11, F_RX_BW = 0x12, F_AFC_BW = 0x13,
    F_DETECT = 0x1F, F_PREAMBLE = 0x25, F_SYNC_CONFIG = 0x27, F_SYNC = 0x28, F_PACKET1 = 0x30, F_PACKET2 = 0x31, F_LENGTH = 0x32,
    F_FIFO_THRESH = 0x35, F_IRQ1 = 0x3E, F_IRQ2 = 0x3F
};
enum { FM_SLEEP = 0x00, FM_STDBY = 0x01, FM_TX = 0x03, FM_RX = 0x05 };
enum { F1_SYNC = 0x01, F1_PREAMBLE = 0x02, F2_CRC_OK = 0x02, F2_PAYLOAD = 0x04, F2_SENT = 0x08, F2_OVERRUN = 0x10, F2_LEVEL = 0x20, F2_EMPTY = 0x40 };
#define FSK_FIFO   64
#define FSK_LEVEL  31               /* F2_LEVEL: more than this many bytes in the FIFO */
#define FSK_NOISE  (-116)           /* dBm in 167 kHz with a noise figure of 6 dB */

/* First byte of every SPI access: address with bit 7 = 1 to write, 0 to read (datasheet 2.2) */
uint8_t sx127x_read(sx127x_t *r, uint8_t reg)
{
    r->bus->select(r->ctx, r->index, true);
    r->bus->xfer(r->ctx, reg & 0x7F);
    uint8_t v = r->bus->xfer(r->ctx, 0);
    r->bus->select(r->ctx, r->index, false);
    return v;
}

void sx127x_write(sx127x_t *r, uint8_t reg, uint8_t v)
{
    r->bus->select(r->ctx, r->index, true);
    r->bus->xfer(r->ctx, reg | 0x80);
    r->bus->xfer(r->ctx, v);
    r->bus->select(r->ctx, r->index, false);
}

static void mode(sx127x_t *r, uint8_t m)
{
    if (r->cfg.freq_hz < 525000000u) m |= M_LOWFREQ;
    sx127x_write(r, R_OP_MODE, m);
}

static void burst(sx127x_t *r, uint8_t *d, size_t n, bool write)
{
    r->bus->select(r->ctx, r->index, true);
    r->bus->xfer(r->ctx, write ? R_FIFO | 0x80 : R_FIFO);
    for (size_t i = 0; i < n; i++) { uint8_t v = r->bus->xfer(r->ctx, write ? d[i] : 0); if (!write) d[i] = v; }
    r->bus->select(r->ctx, r->index, false);
}

static void receive(sx127x_t *r)
{
    r->transmitting = false;
    if (r->cfg.fsk) {
        mode(r, FM_STDBY);
        sx127x_write(r, F_IRQ2, F2_OVERRUN);                    /* empties the FIFO */
        r->at = r->total = 0;
        r->synced = false;
        mode(r, FM_RX);
        return;
    }
    sx127x_write(r, R_IRQ, 0xFF);
    sx127x_write(r, R_DIO_MAP1, 0x00);                          /* DIO0 = RxDone */
    sx127x_write(r, R_FIFO_PTR, 0);
    mode(r, M_RX);
}

static bool init_fsk(sx127x_t *r)
{
    static const uint8_t set[][2] = {
        { F_BITRATE, 0x02 }, { F_BITRATE + 1, 0x80 },           /* 32 MHz / 640 = 50 kbit/s */
        { F_FDEV, 0x01 }, { F_FDEV + 1, 0x9A },                 /* 410 * 61.035 Hz = 25 kHz */
        { F_PA_RAMP, 0x49 },                                    /* Gaussian, BT = 0.5 */
        { F_RX_CONFIG, 0x1E }, { F_RSSI_CONFIG, 0x02 },         /* automatic frequency and gain, from the preamble */
        { F_RX_BW, 0x12 }, { F_AFC_BW, 0x02 },                  /* 83 and 125 kHz on each side */
        { F_DETECT, 0xAA }, { F_PREAMBLE, 0 }, { F_PREAMBLE + 1, 5 },
        { F_SYNC_CONFIG, 0x53 }, { F_SYNC, 0xA5 }, { F_SYNC + 1, 0x2D }, { F_SYNC + 2, 0xD4 }, { F_SYNC + 3, 0xC3 },
        { F_PACKET1, 0xD8 }, { F_PACKET2, 0x40 }, { F_LENGTH, 0xFF },   /* variable length, whitening, CRC */
        { F_FIFO_THRESH, 0x80 | FSK_LEVEL }, { R_DIO_MAP1, 0x00 },      /* DIO0 = PayloadReady or PacketSent */
    };
    mode(r, FM_STDBY);
    r->bus->delay_ms(r->ctx, 1);
    for (size_t i = 0; i < sizeof set / sizeof *set; i++) sx127x_write(r, set[i][0], set[i][1]);
    return sx127x_read(r, F_SYNC) == 0xA5 && sx127x_read(r, F_BITRATE + 1) == 0x80;
}

bool sx127x_init(sx127x_t *r, const sx127x_bus_t *bus, void *ctx, int index, const sx127x_cfg_t *cfg)
{
    memset(r, 0, sizeof *r);
    r->bus = bus; r->ctx = ctx; r->index = index; r->cfg = *cfg;
    if (!cfg->fsk && (cfg->sf < 7 || cfg->sf > 12 || cfg->cr < 5 || cfg->cr > 8)) return false;

    bus->select(ctx, index, false);
    bus->reset(ctx, index, true);
    bus->delay_ms(ctx, 2);                                      /* > 100 us */
    bus->reset(ctx, index, false);
    bus->delay_ms(ctx, 6);                                      /* > 5 ms */
    if (sx127x_read(r, R_VERSION) != 0x12) return false;

    sx127x_write(r, R_OP_MODE, 0x00);                           /* the LoRa bit can only change in sleep */
    bus->delay_ms(ctx, 2);
    mode(r, cfg->fsk ? FM_SLEEP : M_SLEEP);

    uint32_t frf = (uint32_t)(((uint64_t)cfg->freq_hz << 19) / 32000000u);
    sx127x_write(r, R_FRF, (uint8_t)(frf >> 16));
    sx127x_write(r, R_FRF + 1, (uint8_t)(frf >> 8));
    sx127x_write(r, R_FRF + 2, (uint8_t)frf);

    int8_t p = cfg->power_dbm < 2 ? 2 : cfg->power_dbm > 20 ? 20 : cfg->power_dbm;
    bool high = p > 17;
    sx127x_write(r, R_PA_CONFIG, (uint8_t)(0x80 | 0x70 | (high ? p - 5 : p - 2)));   /* PA_BOOST */
    sx127x_write(r, R_PA_DAC, high ? 0x87 : 0x84);
    sx127x_write(r, R_OCP, high ? 0x31 : 0x2B);                 /* 140 mA / 100 mA */
    sx127x_write(r, R_LNA, 0x23);                               /* maximum gain, HF boost */

    if (cfg->fsk) {
        if (!init_fsk(r)) return false;
        r->present = true;
        receive(r);
        return true;
    }

    uint8_t bw = cfg->bw_hz >= 500000 ? 9 : cfg->bw_hz >= 250000 ? 8 : 7;
    uint32_t symbol_us = (uint32_t)(((uint64_t)1000000u << cfg->sf) / cfg->bw_hz);
    sx127x_write(r, R_MODEM1, (uint8_t)(bw << 4 | (cfg->cr - 4) << 1));              /* explicit header */
    sx127x_write(r, R_MODEM2, (uint8_t)(cfg->sf << 4 | 0x04));                       /* payload CRC on */
    sx127x_write(r, R_MODEM3, (uint8_t)((symbol_us > 16000 ? 0x08 : 0) | 0x04));     /* LDRO, AGC */
    sx127x_write(r, R_PREAMBLE, 0);
    sx127x_write(r, R_PREAMBLE + 1, 8);
    sx127x_write(r, R_DETECT_THR, 0x0A);
    if (bw == 9) {                                              /* errata 2.1 and 2.3 */
        sx127x_write(r, R_DETECT_OPT, 0xC3);
        sx127x_write(r, R_HIGH_BW1, 0x02);
        sx127x_write(r, R_HIGH_BW2, cfg->freq_hz < 525000000u ? 0x7F : 0x64);
    } else {
        sx127x_write(r, R_DETECT_OPT, 0x43);
        sx127x_write(r, R_IF_FREQ2, 0x40);
        sx127x_write(r, R_IF_FREQ1, 0x00);
        sx127x_write(r, R_HIGH_BW1, 0x03);
    }
    sx127x_write(r, R_SYNC, cfg->sync);
    sx127x_write(r, R_FIFO_TX, 0);
    sx127x_write(r, R_FIFO_RX, 0);
    mode(r, M_STDBY);
    bus->delay_ms(ctx, 1);
    if (sx127x_read(r, R_SYNC) != cfg->sync) return false;      /* writes really arrive */
    r->present = true;
    receive(r);
    return true;
}

bool sx127x_send(sx127x_t *r, const uint8_t *data, size_t len)
{
    if (!r->present || r->transmitting || !len || len > 255) return false;
    if (r->cfg.fsk) {
        mode(r, FM_STDBY);
        sx127x_write(r, F_IRQ2, F2_OVERRUN);
        r->buf[0] = (uint8_t)len;
        memcpy(r->buf + 1, data, len);
        r->total = (uint16_t)(len + 1);
        r->at = r->total < FSK_FIFO ? r->total : FSK_FIFO;
        burst(r, r->buf, r->at, true);
        mode(r, FM_TX);
        r->transmitting = true;
        return true;
    }
    mode(r, M_STDBY);
    sx127x_write(r, R_IRQ, 0xFF);
    sx127x_write(r, R_DIO_MAP1, 0x40);                          /* DIO0 = TxDone */
    sx127x_write(r, R_FIFO_PTR, 0);
    r->bus->select(r->ctx, r->index, true);
    r->bus->xfer(r->ctx, R_FIFO | 0x80);
    for (size_t i = 0; i < len; i++) r->bus->xfer(r->ctx, data[i]);
    r->bus->select(r->ctx, r->index, false);
    sx127x_write(r, R_LENGTH, (uint8_t)len);
    mode(r, M_TX);
    r->transmitting = true;
    return true;
}

static sx127x_event_t service_fsk(sx127x_t *r, sx127x_packet_t *p)
{
    uint8_t f = sx127x_read(r, F_IRQ2);
    if (r->transmitting) {
        if (r->at < r->total && !(f & F2_LEVEL)) {              /* 31 bytes or less remain: there is room for 32 */
            uint16_t n = (uint16_t)(r->total - r->at > 32 ? 32 : r->total - r->at);
            burst(r, r->buf + r->at, n, true);
            r->at = (uint16_t)(r->at + n);
            return SX_NONE;
        }
        if (!(f & F2_SENT)) return SX_NONE;
        receive(r);                                             /* if the FIFO ran out, the chunk was cut: the network repeats it */
        return SX_TX_DONE;
    }
    if (!r->synced && (sx127x_read(r, F_IRQ1) & F1_SYNC)) {     /* the level is only there while the chunk arrives */
        r->synced = true;
        r->rssi = (int16_t)(-(sx127x_read(r, F_RSSI) / 2));
    }
    if (f & F2_OVERRUN) { receive(r); return SX_RX_CORRUPT; }
    if (!(f & F2_PAYLOAD)) {
        if ((f & F2_LEVEL) && r->at + FSK_LEVEL <= 255) { burst(r, r->buf + r->at, FSK_LEVEL, false); r->at += FSK_LEVEL; }
        return SX_NONE;
    }
    if (!r->at) { burst(r, r->buf, 1, false); r->at = 1; }
    r->total = (uint16_t)(r->buf[0] + 1);
    if (r->total > r->at) burst(r, r->buf + r->at, (size_t)(r->total - r->at), false);
    bool ok = (f & F2_CRC_OK) && r->total > 1 && r->at <= r->total;
    if (ok) {
        int snr = r->synced ? r->rssi - FSK_NOISE : 0;
        p->len = r->buf[0];
        memcpy(p->data, r->buf + 1, p->len);
        p->rssi = r->synced ? r->rssi : FSK_NOISE;
        p->snr = (int8_t)(snr > 100 ? 100 : snr);
    }
    receive(r);
    return ok ? SX_RX_DONE : SX_RX_CORRUPT;
}

sx127x_event_t sx127x_service(sx127x_t *r, sx127x_packet_t *p)
{
    if (!r->present) return SX_NONE;
    if (r->cfg.fsk) return service_fsk(r, p);
    uint8_t irq = sx127x_read(r, R_IRQ);
    if (r->transmitting) {
        if (!(irq & I_TX_DONE)) return SX_NONE;
        receive(r);
        return SX_TX_DONE;
    }
    if (!(irq & I_RX_DONE)) return SX_NONE;
    sx127x_write(r, R_IRQ, 0xFF);
    if (irq & I_CRC_ERROR) return SX_RX_CORRUPT;

    p->len = sx127x_read(r, R_RX_BYTES);
    sx127x_write(r, R_FIFO_PTR, sx127x_read(r, R_FIFO_CUR));
    r->bus->select(r->ctx, r->index, true);
    r->bus->xfer(r->ctx, R_FIFO);
    for (int i = 0; i < p->len; i++) p->data[i] = r->bus->xfer(r->ctx, 0);
    r->bus->select(r->ctx, r->index, false);
    int8_t q4 = (int8_t)sx127x_read(r, R_PKT_SNR);
    p->snr = (int8_t)(q4 / 4);
    p->rssi = (int16_t)((r->cfg.freq_hz < 525000000u ? -164 : -157) + sx127x_read(r, R_PKT_RSSI) + (q4 < 0 ? q4 / 4 : 0));
    return p->len ? SX_RX_DONE : SX_NONE;
}

bool sx127x_busy(sx127x_t *r)
{
    if (!r->present) return false;
    if (r->transmitting) return true;
    if (r->cfg.fsk) return r->synced || r->at || (sx127x_read(r, F_IRQ1) & (F1_SYNC | F1_PREAMBLE)) || -(sx127x_read(r, F_RSSI) / 2) > FSK_NOISE + 12;
    if (sx127x_read(r, R_IRQ) & I_RX_DONE) return true;         /* a packet waits: do not overwrite it */
    if (sx127x_read(r, R_MODEM_STAT) & 0x0B) return true;       /* signal detected, synchronised or header valid */
    mode(r, M_STDBY);
    sx127x_write(r, R_IRQ, 0xFF);
    mode(r, M_CAD);
    uint8_t irq = 0;
    uint32_t limit = 3 + (uint32_t)((3000u << r->cfg.sf) / r->cfg.bw_hz);
    while (limit-- && !((irq = sx127x_read(r, R_IRQ)) & I_CAD_DONE)) r->bus->delay_ms(r->ctx, 1);
    receive(r);
    return (irq & I_CAD_DETECTED) != 0;
}

void sx127x_sleep(sx127x_t *r) { if (r->present) mode(r, r->cfg.fsk ? FM_SLEEP : M_SLEEP); }
