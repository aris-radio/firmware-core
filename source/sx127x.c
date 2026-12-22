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

static void receive(sx127x_t *r)
{
    r->transmitting = false;
    sx127x_write(r, R_IRQ, 0xFF);
    sx127x_write(r, R_DIO_MAP1, 0x00);                          /* DIO0 = RxDone */
    sx127x_write(r, R_FIFO_PTR, 0);
    mode(r, M_RX);
}

bool sx127x_init(sx127x_t *r, const sx127x_bus_t *bus, void *ctx, int index, const sx127x_cfg_t *cfg)
{
    memset(r, 0, sizeof *r);
    r->bus = bus; r->ctx = ctx; r->index = index; r->cfg = *cfg;
    if (cfg->sf < 7 || cfg->sf > 12 || cfg->cr < 5 || cfg->cr > 8) return false;

    bus->select(ctx, index, false);
    bus->reset(ctx, index, true);
    bus->delay_ms(ctx, 2);                                      /* > 100 us */
    bus->reset(ctx, index, false);
    bus->delay_ms(ctx, 6);                                      /* > 5 ms */
    if (sx127x_read(r, R_VERSION) != 0x12) return false;

    sx127x_write(r, R_OP_MODE, 0x00);                           /* the LoRa bit can only change in sleep */
    bus->delay_ms(ctx, 2);
    mode(r, M_SLEEP);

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

sx127x_event_t sx127x_service(sx127x_t *r, sx127x_packet_t *p)
{
    if (!r->present) return SX_NONE;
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

void sx127x_sleep(sx127x_t *r) { if (r->present) mode(r, M_SLEEP); }
