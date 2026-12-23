/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
/* Semtech SX1262/SX1268, LoRa and FSK, on the air the same as sx127x.c. Section numbers are those of the datasheet of the SX1262, rev. 2.
 * Modules that switch the antenna with DIO2 work as they are. A TCXO supplied by DIO3 is found by itself. */
#include "arisr_radio.h"

enum {
    C_CLEAR_IRQ = 0x02, C_CLEAR_ERRORS = 0x07, C_IRQ_MASK = 0x08, C_WRITE_REG = 0x0D, C_WRITE_BUF = 0x0E, C_GET_IRQ = 0x12, C_RX_STATUS = 0x13,
    C_PKT_STATUS = 0x14, C_RSSI = 0x15, C_GET_ERRORS = 0x17, C_READ_REG = 0x1D, C_READ_BUF = 0x1E, C_STANDBY = 0x80, C_RX = 0x82, C_TX = 0x83,
    C_SLEEP = 0x84, C_FREQUENCY = 0x86, C_CAD_PARAMS = 0x88, C_CALIBRATE = 0x89, C_PACKET_TYPE = 0x8A, C_MODULATION = 0x8B, C_PACKET = 0x8C,
    C_TX_PARAMS = 0x8E, C_BUF_BASE = 0x8F, C_FALLBACK = 0x93, C_PA_CONFIG = 0x95, C_TCXO = 0x97, C_CAL_IMAGE = 0x98, C_RF_SWITCH = 0x9D, C_CAD = 0xC5
};
enum { I_TX_DONE = 0x01, I_RX_DONE = 0x02, I_PREAMBLE = 0x04, I_SYNC = 0x08, I_HEADER = 0x10, I_CRC = 0x40, I_CAD_DONE = 0x80, I_CAD_FOUND = 0x100, I_ALL = 0x3FF };
enum { REG_WHITENING = 0x06B8, REG_FSK_SYNC = 0x06C0, REG_IQ = 0x0736, REG_SYNC = 0x0740, REG_TX_MOD = 0x0889, REG_RX_GAIN = 0x08AC, REG_CLAMP = 0x08D8 };
enum { STANDBY_RC = 0, STANDBY_XOSC = 1, ERR_XOSC = 0x20 };

static bool ready(radio_t *r)                       /* 8.3.1: BUSY rises up to 600 ns after NSS */
{
    for (volatile int i = 0; i < 32; i++) { }
    for (int i = 0; i < 1000; i++) if (!r->bus->busy(r->ctx, r->index)) return true;
    for (int i = 0; i < 30; i++) { if (!r->bus->busy(r->ctx, r->index)) return true; r->bus->delay_ms(r->ctx, 1); }
    return false;
}

/* Every access: opcode, n bytes out, then m bytes in. */
static void spi(radio_t *r, uint8_t op, const uint8_t *out, size_t n, uint8_t *in, size_t m)
{
    if (!ready(r)) return;                          /* a chip that hangs is found by the time limit of the transmission */
    r->bus->select(r->ctx, r->index, true);
    r->bus->xfer(r->ctx, op);
    for (size_t i = 0; i < n; i++) r->bus->xfer(r->ctx, out[i]);
    for (size_t i = 0; i < m; i++) in[i] = r->bus->xfer(r->ctx, 0);
    r->bus->select(r->ctx, r->index, false);
}
#define CMD(r, op, ...) do { const uint8_t d_[] = { __VA_ARGS__ }; spi(r, op, d_, sizeof d_, NULL, 0); } while (0)

/* The first byte of an answer is the status */
static void get(radio_t *r, uint8_t op, uint8_t *in, size_t m) { const uint8_t nop = 0; spi(r, op, &nop, 1, in, m); }

static uint8_t read_reg(radio_t *r, uint16_t a)
{
    const uint8_t h[3] = { (uint8_t)(a >> 8), (uint8_t)a, 0 };
    uint8_t v = 0;
    spi(r, C_READ_REG, h, 3, &v, 1);
    return v;
}
static void write_reg(radio_t *r, uint16_t a, uint8_t v) { CMD(r, C_WRITE_REG, (uint8_t)(a >> 8), (uint8_t)a, v); }

static uint16_t irq(radio_t *r) { uint8_t v[2] = { 0, 0 }; get(r, C_GET_IRQ, v, 2); return (uint16_t)(v[0] << 8 | v[1]); }
static void clear(radio_t *r, uint16_t bits) { CMD(r, C_CLEAR_IRQ, (uint8_t)(bits >> 8), (uint8_t)bits); }

static void packet(radio_t *r, uint8_t len)         /* length to send, or longest one to receive */
{
    if (r->cfg.fsk) CMD(r, C_PACKET, 0, 40, 5, 32, 0, 1, len, 6, 1);    /* preamble 40 bits, detected with 16; sync 32; variable length; CRC inverted; whitening */
    else CMD(r, C_PACKET, 0, 8, 0, len, 1, 0);                          /* preamble 8, explicit header, CRC, normal IQ */
}

static void receive(radio_t *r)
{
    r->transmitting = false;
    CMD(r, C_STANDBY, STANDBY_XOSC);
    CMD(r, C_BUF_BASE, 0, 0);
    packet(r, 255);
    clear(r, I_ALL);
    CMD(r, C_RX, 0xFF, 0xFF, 0xFF);                                     /* until told otherwise */
}

static bool crystal(radio_t *r)                     /* 13.3.6: does the 32 MHz oscillator start? */
{
    uint8_t e[2] = { 0xFF, 0xFF };
    CMD(r, C_CLEAR_ERRORS, 0, 0);
    CMD(r, C_STANDBY, STANDBY_XOSC);
    get(r, C_GET_ERRORS, e, 2);
    return !(e[1] & ERR_XOSC);
}

static bool init(radio_t *r)
{
    const radio_cfg_t *c = &r->cfg;
    if (!r->bus->busy || !ready(r)) return false;   /* without the BUSY wire this chip cannot be used */
    CMD(r, C_STANDBY, STANDBY_RC);
    if (read_reg(r, REG_SYNC) != 0x14 || read_reg(r, REG_SYNC + 1) != 0x24) return false;       /* its value after a reset */

    if (!crystal(r)) {
        CMD(r, C_TCXO, 2, 0, 0x01, 0x40);           /* 1.8 V, and 5 ms to settle */
        CMD(r, C_STANDBY, STANDBY_RC);
        CMD(r, C_CALIBRATE, 0x7F);                  /* the one of the start had no clock (13.3.6) */
        if (!crystal(r)) return false;
    }
    CMD(r, C_RF_SWITCH, 1);                         /* DIO2 is high while it transmits */
    CMD(r, C_FALLBACK, 0x30);                       /* keeps the oscillator running after each packet */

    uint32_t mhz = c->freq_hz / 1000000u;           /* 9.2.1 */
    static const uint16_t band[][3] = { { 430, 0x6B, 0x6F }, { 470, 0x75, 0x81 }, { 779, 0xC1, 0xC5 }, { 863, 0xD7, 0xDB }, { 902, 0xE1, 0xE9 } };
    size_t b = 4;
    while (b && mhz < band[b][0]) b--;
    CMD(r, C_CAL_IMAGE, (uint8_t)band[b][1], (uint8_t)band[b][2]);

    CMD(r, C_PACKET_TYPE, c->fsk ? 0 : 1);
    uint32_t f = (uint32_t)(((uint64_t)c->freq_hz << 25) / 32000000u);
    CMD(r, C_FREQUENCY, (uint8_t)(f >> 24), (uint8_t)(f >> 16), (uint8_t)(f >> 8), (uint8_t)f);

    int8_t p = c->power_dbm < 2 ? 2 : c->power_dbm > 20 ? 20 : c->power_dbm;
    CMD(r, C_PA_CONFIG, 4, 7, 0, 1);
    write_reg(r, REG_CLAMP, read_reg(r, REG_CLAMP) | 0x1E);             /* 15.2 */
    CMD(r, C_TX_PARAMS, (uint8_t)p, 4);                                 /* ramp of 200 us */
    write_reg(r, REG_RX_GAIN, 0x96);                                    /* 9.6: most sensitive */

    bool wide = !c->fsk && c->bw_hz >= 500000;
    uint8_t mod = read_reg(r, REG_TX_MOD);
    write_reg(r, REG_TX_MOD, wide ? mod & 0xFB : mod | 0x04);           /* 15.1 */
    if (c->fsk) {
        static const uint8_t sync[] = { 0xA5, 0x2D, 0xD4, 0xC3 };
        CMD(r, C_MODULATION, 0x00, 0x50, 0x00, 0x09, 0x12, 0x00, 0x66, 0x66);   /* 50 kbit/s, Gaussian BT 0.5, filter of 187 kHz, 25 kHz */
        for (uint16_t i = 0; i < 4; i++) write_reg(r, REG_FSK_SYNC + i, sync[i]);
        write_reg(r, REG_WHITENING, read_reg(r, REG_WHITENING) | 1);    /* seed 0x1FF, that of the SX127x. The other bits must stay */
        write_reg(r, REG_WHITENING + 1, 0xFF);
    } else {
        uint32_t symbol_us = (uint32_t)(((uint64_t)1000000u << c->sf) / c->bw_hz);
        CMD(r, C_MODULATION, c->sf, wide ? 6 : c->bw_hz >= 250000 ? 5 : 4, (uint8_t)(c->cr - 4), symbol_us > 16000);
        write_reg(r, REG_IQ, read_reg(r, REG_IQ) | 0x04);               /* 15.4 */
        write_reg(r, REG_SYNC, (uint8_t)((c->sync & 0xF0) | 4));        /* 0xA5 of an SX127x is 0xA454 here */
        write_reg(r, REG_SYNC + 1, (uint8_t)(c->sync << 4 | 4));
        CMD(r, C_CAD_PARAMS, 2, (uint8_t)(c->sf + 13), 10, 0, 0, 0, 0); /* 4 symbols, then standby */
    }
    CMD(r, C_IRQ_MASK, I_ALL >> 8, I_ALL & 0xFF, 0, I_TX_DONE | I_RX_DONE, 0, 0, 0, 0);
    receive(r);
    return read_reg(r, REG_RX_GAIN) == 0x96;                            /* writes really arrive */
}

static bool send(radio_t *r, const uint8_t *data, size_t len)
{
    CMD(r, C_STANDBY, STANDBY_XOSC);
    packet(r, (uint8_t)len);
    if (!ready(r)) return false;
    r->bus->select(r->ctx, r->index, true);
    r->bus->xfer(r->ctx, C_WRITE_BUF);
    r->bus->xfer(r->ctx, 0);
    for (size_t i = 0; i < len; i++) r->bus->xfer(r->ctx, data[i]);
    r->bus->select(r->ctx, r->index, false);
    clear(r, I_ALL);
    CMD(r, C_TX, 0, 0, 0);
    r->transmitting = true;
    return true;
}

static radio_event_t service(radio_t *r, radio_packet_t *p)
{
    uint16_t q = irq(r);
    if (r->transmitting) {
        if (!(q & I_TX_DONE)) return RADIO_NONE;
        receive(r);
        return RADIO_TX_DONE;
    }
    if (!(q & I_RX_DONE)) return RADIO_NONE;
    uint8_t s[3] = { 0, 0, 0 };
    get(r, C_RX_STATUS, s, 2);
    p->len = s[0];
    bool ok = !(q & I_CRC) && p->len;
    if (ok) {
        const uint8_t from[2] = { s[1], 0 };
        spi(r, C_READ_BUF, from, 2, p->data, p->len);
        get(r, C_PKT_STATUS, s, 3);
        if (r->cfg.fsk) {
            p->rssi = (int16_t)-(s[1] / 2);
            int snr = p->rssi - FSK_NOISE;
            p->snr = (int8_t)(snr > 100 ? 100 : snr);
        } else {
            p->snr = (int8_t)((int8_t)s[1] / 4);
            p->rssi = (int16_t)-(s[p->snr < 0 ? 2 : 0] / 2);            /* below the noise, the power of the signal alone */
        }
    }
    receive(r);
    return ok ? RADIO_RX_DONE : RADIO_RX_CORRUPT;
}

static bool busy(radio_t *r)
{
    uint16_t q = irq(r);
    if (q & (I_RX_DONE | I_HEADER | I_SYNC)) return true;
    if (q & I_PREAMBLE) { clear(r, I_PREAMBLE); return true; }          /* noise may look like one: the next time only a header counts */
    if (r->cfg.fsk) {
        uint8_t v = 0xFF;
        get(r, C_RSSI, &v, 1);
        return -(v / 2) > FSK_NOISE + 12;
    }
    CMD(r, C_STANDBY, STANDBY_XOSC);
    clear(r, I_ALL);
    spi(r, C_CAD, NULL, 0, NULL, 0);
    uint32_t limit = 3 + (uint32_t)((6000u << r->cfg.sf) / r->cfg.bw_hz);
    while (limit-- && !((q = irq(r)) & I_CAD_DONE)) r->bus->delay_ms(r->ctx, 1);
    receive(r);
    return (q & I_CAD_FOUND) != 0;
}

static void sleep_(radio_t *r) { CMD(r, C_SLEEP, 4); }

const radio_driver_t sx126x_driver = { init, send, service, busy, sleep_ };
