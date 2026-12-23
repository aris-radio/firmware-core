/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
/* The real application against a register-level model of the SX1276, a flash that can lose
 * power in the middle of a write, and a host that speaks the serial protocol. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "arisr_app.h"
#include "lib_arisr_crypt.h"

#define CHECK(c) do { if (!(c)) { printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); exit(1); } } while (0)
enum { NODES = 3, PAGE = 1024, RING = 6000 };

/* ---- SX1276 ---- */
typedef struct { uint8_t reg[128], fifo[256]; int addr; bool write, sel, stuck, absent; uint32_t tx_end, cad_end; int resets;
                 uint8_t f[128], q[64], air[300]; int nq, sent, got, bits; bool sync; } chip_t;      /* FSK: its registers and its FIFO */
typedef struct {
    chip_t chip[2];
    uint8_t flash[2][PAGE];
    int flash_budget;                       /* bytes until power is lost, -1 = never */
    uint8_t out[RING]; size_t n_out, room;
    app_t app;
    bool rebooted;
    int last_link;
    ahi_parser_t host;
} mcu_t;
static mcu_t m[NODES];
static uint32_t now;
static bool link_up[NODES][NODES];
static bool corrupt_next;

static uint32_t freq_of(chip_t *c) { return (uint32_t)c->reg[6] << 16 | c->reg[7] << 8 | c->reg[8]; }

static void chip_reset(chip_t *c) { memset(c->reg, 0, 128); c->reg[1] = 0x09; c->reg[0x42] = 0x12; c->reg[0x39] = 0x12; c->tx_end = c->cad_end = 0; c->resets++; }

static bool on_air(int node, int r)         /* does another node transmit on my channel? */
{
    for (int i = 0; i < NODES; i++) for (int k = 0; k < 2; k++)
        if (i != node && link_up[i][node] && m[i].chip[k].tx_end && freq_of(&m[i].chip[k]) == freq_of(&m[node].chip[r])) return true;
    return false;
}

/* FSK: a byte every 160 us, a FIFO of 64 that runs empty or over if nobody attends to it */
static bool is_fsk(const chip_t *c) { return !(c->reg[1] & 0x80); }
static uint8_t f_flags(const chip_t *c)
{
    return (uint8_t)((c->nq == 0 ? 0x40 : 0) | (c->nq > (c->f[0x35] & 63) ? 0x20 : 0) | (c->f[0x3F] & 0x1E));
}
static void fsk_write(chip_t *c, uint8_t a, uint8_t v)
{
    if (a == 0) { CHECK((c->reg[1] & 7) != 0); if (c->nq < 64) c->q[c->nq++] = v; else c->f[0x3F] |= 0x10; return; }
    if (a == 0x3F) { if (v & 0x10) { c->nq = 0; c->f[0x3F] = 0; } return; }
    CHECK((c->reg[1] & 7) <= 1);
    c->f[a] = v;
}
static uint8_t fsk_read(chip_t *c, uint8_t a)
{
    if (a == 0) { uint8_t v = c->q[0]; CHECK(c->nq > 0); memmove(c->q, c->q + 1, 63); c->nq--; return v; }
    return a == 0x3E ? (uint8_t)(c->sync ? 3 : 0) : a == 0x3F ? f_flags(c) : a == 0x11 ? (c->sync ? 160 : 240) : c->f[a];     /* -80 or -120 dBm */
}

static void chip_write(mcu_t *u, int r, uint8_t a, uint8_t v)
{
    chip_t *c = &u->chip[r];
    if (is_fsk(c) && a == 1 && !(v & 0x80)) {
        c->reg[1] = v; c->f[0x3F] &= 0x10; c->sent = c->got = 0; c->bits = -9 * 160; c->sync = false;   /* preamble and sync first */
        return;
    }
    if (is_fsk(c) && a != 1 && !(a >= 6 && a <= 0x0C) && a != 0x42 && a != 0x40 && a != 0x4D) { fsk_write(c, a, v); return; }
    if (a == 0) { CHECK((c->reg[1] & 7) != 0); c->fifo[c->reg[0x0D]++] = v; return; }
    if (a == 0x12) { c->reg[a] &= (uint8_t)~v; return; }                       /* write one to clear */
    if (a == 0x42) return;                                                     /* read only */
    if (a == 1) {
        if ((c->reg[1] ^ v) & 0x80) CHECK((c->reg[1] & 7) == 0);               /* LoRa bit only in sleep */
        c->reg[1] = v;
        CHECK(((v & 8) != 0) == (freq_of(c) < (uint32_t)(((uint64_t)525000000 << 19) / 32000000)) || (v & 7) == 0);
        if ((v & 7) == 3) c->tx_end = c->stuck ? 0 : now + 1 + arisr_airtime_us(c->reg[0x1E] >> 4, 125000, 5, c->reg[0x22]) / 1000;
        if ((v & 7) == 7) c->cad_end = now + 2;
        return;
    }
    if (a != 0x0D && a != 0x40) CHECK((c->reg[1] & 7) <= 1 || a == 0x22);      /* modem registers: sleep or standby */
    c->reg[a] = v;
}

static void s_select(void *x, int r, bool on)
{
    mcu_t *u = x;
    if (on) CHECK(!u->chip[0].sel && !u->chip[1].sel);                         /* never two chips on the bus */
    u->chip[r].sel = on; u->chip[r].addr = -1;
}
static uint8_t s_xfer(void *x, uint8_t v)
{
    mcu_t *u = x;
    int r = u->chip[1].sel;
    chip_t *c = &u->chip[r];
    CHECK(c->sel);
    if (c->absent) return 0xFF;
    if (c->addr < 0) { c->addr = v & 0x7F; c->write = v & 0x80; return 0; }
    uint8_t a = (uint8_t)c->addr, o = 0;
    if (c->write) chip_write(u, r, a, v);
    else if (is_fsk(c) && a != 1 && !(a >= 6 && a <= 0x0C) && a != 0x42) o = fsk_read(c, a);
    else o = a ? c->reg[a] : c->fifo[c->reg[0x0D]++];
    if (a) c->addr = (c->addr + 1) & 0x7F;
    return o;
}
static void s_reset(void *x, int r, bool on) { mcu_t *u = x; if (on) chip_reset(&u->chip[r]); }

static void fsk_step(int i, int k)              /* 1 ms of a transmitter and of everybody who hears it */
{
    chip_t *c = &m[i].chip[k];
    if (!is_fsk(c) || (c->reg[1] & 7) != 3 || (c->f[0x3F] & 8) || c->stuck) return;
    bool hear[NODES][2];
    for (int j = 0; j < NODES; j++) for (int q = 0; q < 2; q++) {
        chip_t *d = &m[j].chip[q];
        hear[j][q] = j != i && link_up[i][j] && !d->absent && is_fsk(d) && (d->reg[1] & 7) == 5 && freq_of(d) == freq_of(c) && !memcmp(d->f + 0x28, c->f + 0x28, 4);
        if (hear[j][q] && c->sent == 0 && !d->sync) { d->sync = true; d->got = 0; d->bits = c->nq ? c->q[0] + 1 : 0; }
        hear[j][q] = hear[j][q] && d->sync && !(d->f[0x3F] & 4);
    }
    for (c->bits += 1000; c->bits >= 160; c->bits -= 160) {
        if (!c->nq) { c->f[0x3F] |= 8; return; }                               /* sent, or cut because nobody fed it */
        uint8_t v = c->q[0];
        memmove(c->q, c->q + 1, 63); c->nq--; c->sent++;
        for (int j = 0; j < NODES; j++) for (int q = 0; q < 2; q++) if (hear[j][q]) {
            chip_t *d = &m[j].chip[q];
            if (d->nq < 64) d->q[d->nq++] = v; else d->f[0x3F] |= 0x10;
            if (++d->got == d->bits) { d->f[0x3F] |= corrupt_next ? 4 : 6; corrupt_next = false; }
        }
    }
}

static void chips_step(void)
{
    for (int i = 0; i < NODES; i++) for (int k = 0; k < 2; k++) fsk_step(i, k);
    for (int i = 0; i < NODES; i++) for (int k = 0; k < 2; k++) {
        chip_t *c = &m[i].chip[k];
        if (c->tx_end && now >= c->tx_end) {
            c->tx_end = 0;
            c->reg[0x12] |= 0x08; c->reg[1] = (uint8_t)((c->reg[1] & 0xF8) | 1);
            for (int j = 0; j < NODES; j++) for (int q = 0; q < 2; q++) {
                chip_t *d = &m[j].chip[q];
                if (j == i || !link_up[i][j] || d->absent || (d->reg[1] & 0x87) != 0x85) continue;
                if (freq_of(d) != freq_of(c) || d->reg[0x39] != c->reg[0x39] || (d->reg[0x1E] >> 4) != (c->reg[0x1E] >> 4)) continue;
                memcpy(d->fifo, c->fifo, 256);
                d->reg[0x10] = 0; d->reg[0x13] = c->reg[0x22];
                d->reg[0x19] = (uint8_t)(-3 * 4); d->reg[0x1A] = 60;
                d->reg[0x12] |= 0x40 | (corrupt_next ? 0x20 : 0);
                if (corrupt_next) d->fifo[5] ^= 1;
            }
            corrupt_next = false;
        }
        if (c->cad_end && now >= c->cad_end) { c->cad_end = 0; c->reg[0x12] |= 0x04 | (on_air(i, k) ? 1 : 0); c->reg[1] = (uint8_t)((c->reg[1] & 0xF8) | 1); }
    }
}
static void s_delay(void *x, uint32_t ms) { (void)x; while (ms--) { now++; chips_step(); } }
static bool s_dio0(void *x, int r)
{
    chip_t *c = &((mcu_t *)x)->chip[r];
    if (is_fsk(c)) return (c->f[0x3F] & ((c->reg[1] & 7) == 3 ? 8 : 4)) != 0;
    return c->reg[0x40] >> 6 ? (c->reg[0x12] & 0x08) != 0 : (c->reg[0x12] & 0x40) != 0;
}

/* ---- flash, host link, rest of the board ---- */
static void f_read(void *x, int p, uint32_t o, void *d, uint32_t n) { CHECK(o + n <= PAGE); memcpy(d, ((mcu_t *)x)->flash[p] + o, n); }
static bool f_erase(void *x, int p) { mcu_t *u = x; if (!u->flash_budget) return false; memset(u->flash[p], 0xFF, PAGE); return true; }
static bool f_write(void *x, int p, uint32_t o, const void *s, uint32_t n)
{
    mcu_t *u = x;
    CHECK(o % 4 == 0 && n % 4 == 0 && o + n <= PAGE);
    for (uint32_t i = 0; i < n; i++) {
        if (!u->flash_budget) return false;
        if (u->flash_budget > 0) u->flash_budget--;
        CHECK(u->flash[p][o + i] == 0xFF);                                     /* never written twice */
        u->flash[p][o + i] = ((const uint8_t *)s)[i];
    }
    return true;
}
static uint32_t s_millis(void *x) { (void)x; return now; }
static size_t s_space(void *x, int l) { (void)l; mcu_t *u = x; return u->room < RING - u->n_out ? u->room : RING - u->n_out; }
static void s_write(void *x, int l, const uint8_t *d, size_t n) { mcu_t *u = x; CHECK(n <= RING - u->n_out); if (l == LINK_UART) { memcpy(u->out + u->n_out, d, n); u->n_out += n; } u->last_link = l; }
static void s_led(void *x, int l, bool on) { (void)x; (void)l; (void)on; }
static void s_reboot(void *x) { ((mcu_t *)x)->rebooted = true; }
static void s_uid(void *x, uint8_t u[12]) { memset(u, 0x30 + (int)((mcu_t *)x - m), 12); }

static const board_t board = { { s_select, s_xfer, s_reset, s_delay }, { PAGE, f_read, f_erase, f_write }, 2, 1,
                               s_millis, s_dio0, s_space, s_write, s_led, s_reboot, s_uid };

static void power_on(int i) { m[i].n_out = 0; m[i].rebooted = false; m[i].room = RING; memset(&m[i].host, 0, sizeof m[i].host); app_init(&m[i].app, &board, &m[i]); }
static void factory(int i, bool second_radio)
{
    memset(&m[i], 0, sizeof m[i]);
    memset(m[i].flash, 0xFF, sizeof m[i].flash);
    m[i].flash_budget = -1;
    m[i].chip[1].absent = !second_radio;
    chip_reset(&m[i].chip[0]); chip_reset(&m[i].chip[1]);
    power_on(i);
}

static void run(uint32_t ms)
{
    for (uint32_t end = now + ms; (int32_t)(now - end) < 0; ) {
        now++; chips_step();
        for (int i = 0; i < NODES; i++) if (m[i].app.b) {
            if (m[i].rebooted) power_on(i);
            app_poll(&m[i].app);
        }
    }
}

static void put(int i, uint8_t type, const void *d, uint16_t n)
{
    uint8_t f[AHI_MAX + 8] = { AHI_SOF, (uint8_t)((n + 1) >> 8), (uint8_t)(n + 1), type };
    if (n) memcpy(f + 4, d, n);
    uint16_t c = ARISR_crypt_crc16_calculate(f + 1, (size_t)n + 3);
    f[4 + n] = (uint8_t)(c >> 8); f[5 + n] = (uint8_t)c;
    for (int k = 0; k < n + 6; k++) app_host_byte(&m[i].app, LINK_UART, f[k]);
}
/* Next frame of this type sent by the module, discarding everything before it. */
static const ahi_parser_t *get(int i, uint8_t type)
{
    mcu_t *u = &m[i];
    for (size_t k = 0; k < u->n_out; k++)
        if (ahi_feed(&u->host, u->out[k]) && u->host.type == type) {
            memmove(u->out, u->out + k + 1, u->n_out - k - 1); u->n_out -= k + 1;
            return &u->host;
        }
    u->n_out = 0;
    return NULL;
}
static const ahi_parser_t *ask(int i, uint8_t type, const void *d, uint16_t n) { m[i].n_out = 0; put(i, type, d, n); return get(i, type | 0x80); }

static void provision(int i, uint8_t netb)
{
    uint8_t c[80] = { CFG_NET_A, 20, 'A','R','I','S', 1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16, CFG_COUNTER, 4, 0, 1, 0, 0 };
    uint16_t n = 28;
    if (netb) { const uint8_t b[] = { CFG_NET_B, 4, 'P','U','B','1', CFG_FREQ_B, 4, 0x33, 0xD3, 0xE6, 0x08, CFG_ROLE, 1, 3 }; memcpy(c + n, b, sizeof b); n = (uint16_t)(n + sizeof b); }
    m[i].n_out = 0;
    put(i, AHI_SET_CONFIG, c, n); CHECK(get(i, AHI_OK));
    put(i, AHI_SAVE, NULL, 0); CHECK(get(i, AHI_OK));
}

/* ---- tests ---- */
static void test_provisioning(void)
{
    factory(0, false);
    const ahi_parser_t *p = get(0, AHI_READY);
    CHECK(p && p->buf[0] == 1);                                                /* unprovisioned */
    CHECK((m[0].chip[0].reg[1] & 7) != 3);
    const uint8_t s[] = { 1, 0, 1, 1,2,3,4,5,6, 'x' };
    m[0].n_out = 0; put(0, AHI_SEND, s, sizeof s); CHECK(get(0, AHI_ERROR));
    provision(0, 0);
    run(200);
    p = get(0, AHI_READY); CHECK(p && p->buf[0] == 0);
    p = ask(0, AHI_INFO, NULL, 0); CHECK(p && p->buf[0] == 1 && p->buf[1] == 0 && p->buf[2] == 3 && p->buf[20] == 1);
    CHECK(m[0].chip[0].reg[0x39] == 0xA5);
    CHECK(freq_of(&m[0].chip[0]) == (uint32_t)(((uint64_t)arisr_region(ARISR_EU868)->freq_hz << 19) / 32000000));
    CHECK((m[0].app.radio[0].cfg.power_dbm) <= 14);
    p = ask(0, AHI_GET_CONFIG, NULL, 0); CHECK(p);
    for (int k = 0; k + 4 <= p->len; k++) CHECK(memcmp(p->buf + k, "\1\2\3\4", 4));   /* the key never comes out */
    CHECK(m[0].app.node.counter >= 0x10000);                                   /* CFG_COUNTER honoured */
    const uint8_t bad[] = { CFG_SF, 1, 9, CFG_ROLE, 1, 77 };                   /* all or nothing */
    m[0].n_out = 0; put(0, AHI_SET_CONFIG, bad, sizeof bad); CHECK(get(0, AHI_ERROR)); CHECK(m[0].app.edit.sf == 7);
    const uint8_t huge[] = { AHI_SOF, 0xFF, 0xFF, AHI_SEND };
    m[0].n_out = 0; for (int k = 0; k < 4; k++) app_host_byte(&m[0].app, LINK_UART, huge[k]);
    p = get(0, AHI_ERROR); CHECK(p && p->buf[0] == AHI_SEND && p->buf[1] == kARISR_ERR_BUFFER_OVERFLOW);
    const uint8_t half[] = { AHI_SOF, 0, 200, AHI_SEND, 1, 2, 3 };
    for (size_t k = 0; k < sizeof half; k++) app_host_byte(&m[0].app, LINK_UART, half[k]);
    run(400); CHECK(ask(0, AHI_INFO, NULL, 0));
    const uint8_t cut[] = { CFG_FREQ_A, 4, 1 };
    m[0].n_out = 0; put(0, AHI_SET_CONFIG, cut, sizeof cut); CHECK(get(0, AHI_ERROR));
}

static void pair(void)
{
    for (int i = 0; i < NODES; i++) for (int j = 0; j < NODES; j++) link_up[i][j] = i != j;
    memset(m, 0, sizeof m);
    factory(0, false); factory(1, false);
    provision(0, 0); provision(1, 0);
    run(20000);
}

static void test_message(void)
{
    pair();
    uint8_t s[300] = { ARISR_SEND_RELIABLE, 0, 1 };
    memcpy(s + 3, m[1].app.mac, 6);
    for (int i = 9; i < 300; i++) s[i] = (uint8_t)i;
    m[1].n_out = 0;
    const ahi_parser_t *p = ask(0, AHI_SEND, s, 300); CHECK(p && p->len == 2);
    uint8_t h[2] = { p->buf[0], p->buf[1] };
    uint32_t tx = m[0].app.node.stats.tx;
    corrupt_next = true;                                                       /* the first chunk is lost to noise */
    run(8000);
    p = get(1, AHI_MESSAGE);
    CHECK(p && p->len == 19 + 291 && p->buf[1] == 1 && !memcmp(p->buf + 7, m[0].app.mac, 6) && !memcmp(p->buf + 19, s + 9, 291));
    p = get(0, AHI_RESULT); CHECK(p && !memcmp(p->buf, h, 2) && p->buf[2] == 1);
    CHECK(!corrupt_next && m[0].app.node.stats.tx - tx >= 3);                  /* two chunks, one of them repeated */
    p = ask(0, AHI_PEERS, NULL, 0); CHECK(p && p->len == 29 && (p->buf[1] & 7) == 7 && (int8_t)p->buf[4] == -3);
    CHECK((int16_t)(p->buf[5] << 8 | p->buf[6]) == -157 + 60 - 3);
    p = ask(0, AHI_STATS, NULL, 0); CHECK(p && p->len == sizeof(arisr_stats_t));
}

static void test_monitor_and_slow_host(void)
{
    pair();
    const uint8_t on = 1;
    put(1, AHI_MONITOR, &on, 1);
    uint8_t s[] = { 0, 0, 1, 0xFF,0xFF,0xFF,0xFF,0xFF,0xFF, 'h', 'i' };
    m[1].n_out = 0; put(0, AHI_SEND, s, sizeof s); run(3000);
    const ahi_parser_t *p = get(1, AHI_CHUNK); CHECK(p && p->buf[0] == 0);
    m[1].room = 10; m[1].n_out = 0;                                            /* the host stops reading */
    put(0, AHI_SEND, s, sizeof s); run(3000);
    CHECK(m[1].n_out < 10 && m[1].app.lost >= 1);
    m[1].room = RING; m[1].n_out = 0;
    put(0, AHI_SEND, s, sizeof s); run(3000); CHECK(get(1, AHI_MESSAGE));      /* and recovers */
}

static void test_stuck_radio(void)
{
    pair();
    int before = m[0].chip[0].resets;
    m[0].chip[0].stuck = true;
    uint8_t s[] = { 0, 0, 1, 0xFF,0xFF,0xFF,0xFF,0xFF,0xFF, 'h', 'i' };
    put(0, AHI_SEND, s, sizeof s); run(2000);
    m[0].chip[0].stuck = false;
    run(16000);
    CHECK(m[0].chip[0].resets == before + 1);
    m[1].n_out = 0; put(0, AHI_SEND, s, sizeof s); run(3000); CHECK(get(1, AHI_MESSAGE));
}

static void test_reboot_counter(void)
{
    pair();
    uint8_t s[] = { 1, 0, 1, 0,0,0,0,0,0, 'z' };
    memcpy(s + 3, m[1].app.mac, 6);
    uint32_t used = m[0].app.node.counter;
    for (int k = 0; k < 5; k++) {
        power_on(0); CHECK(m[0].app.running && m[0].app.node.counter >= used);
        run(3000); m[1].n_out = 0; put(0, AHI_SEND, s, sizeof s); run(4000);
        CHECK(get(1, AHI_MESSAGE));                                            /* no replay rejection */
        used = m[0].app.node.counter;
    }
}

static bool give_key(int i, const uint8_t mac[6], uint8_t admin, uint8_t serial, uint8_t key)
{
    uint8_t c[45];
    memcpy(c, mac, 6); memset(c + 6, admin, 16); memset(c + 22, 0, 6); c[27] = serial; c[28] = 0; memset(c + 29, key, 16);
    m[i].n_out = 0; put(i, AHI_SET_KEY, c, sizeof c); run(4000);
    const ahi_parser_t *p = get(i, AHI_KEY_RESULT);
    return p && p->len == 7 && !memcmp(p->buf, mac, 6) && p->buf[6] == 0;
}

static void test_key_by_radio(void)
{
    pair();
    uint8_t adm[18] = { CFG_ADMIN, 16 }, k9[16], s[] = { 1, 0, 1, 0,0,0,0,0,0, 'z' }, zero = 0;
    memset(adm + 2, 7, 16); memset(k9, 9, 16); memcpy(s + 3, m[1].app.mac, 6);
    CHECK(!give_key(0, m[1].app.mac, 7, 1, 9));                                /* it has no administration key: it does not obey */
    put(1, AHI_SET_CONFIG, adm, sizeof adm); put(1, AHI_SAVE, NULL, 0); run(15000);
    const ahi_parser_t *p = ask(1, AHI_GET_CONFIG, NULL, 0); CHECK(p && p->buf[p->len - 6] == CFG_ADMIN && p->buf[p->len - 4] == 1);
    CHECK(!give_key(0, m[1].app.mac, 8, 2, 9) && !m[1].app.node.alt_for);      /* another administration key */
    CHECK(give_key(0, m[1].app.mac, 7, 5, 8) && m[1].app.cfg.next_net == 1);
    CHECK(!give_key(0, m[1].app.mac, 7, 5, 9) && !give_key(0, m[1].app.mac, 7, 4, 9) && m[1].app.cfg.next_key[0] == 8);    /* old orders */
    CHECK(give_key(0, m[1].app.mac, 7, 6, 9));
    m[0].n_out = 0; put(0, AHI_USE_KEY, &zero, 1); CHECK(get(0, AHI_ERROR));   /* it does not have the key itself */
    CHECK(give_key(0, m[0].app.mac, 0, 0, 9));
    power_on(1); CHECK(m[1].app.running && m[1].app.node.alt_for == 1);        /* it was stored */
    run(20000); CHECK(memcmp(m[0].app.cfg.net_key[0], k9, 16));                /* nobody changes until told */
    put(1, AHI_SET_CONFIG, (const uint8_t[]){ CFG_POWER, 1, 5 }, 3);           /* unsaved edits survive the change */
    m[0].n_out = 0; put(0, AHI_USE_KEY, &zero, 1); CHECK(get(0, AHI_OK));
    run(5000);
    for (int i = 0; i < 2; i++) CHECK(!memcmp(m[i].app.cfg.net_key[0], k9, 16) && !memcmp(m[i].app.edit.net_key[0], k9, 16) && !m[i].app.cfg.next_net);
    CHECK(m[1].app.edit.power == 5 && m[1].app.cfg.power != 5);
    power_on(0); power_on(1); run(20000);
    CHECK(!memcmp(m[1].app.node.nets[0].key, k9, 16) && !m[1].app.node.alt_for);
    m[1].n_out = 0; put(0, AHI_SEND, s, sizeof s); run(4000); CHECK(get(1, AHI_MESSAGE));
    s[0] = 1 | ARISR_SEND_ADMIN;                                               /* a host cannot send orders of its own */
    m[1].n_out = 0; put(0, AHI_SEND, s, sizeof s); run(4000); CHECK(get(1, AHI_MESSAGE));
}

static void test_fsk(void)                                                     /* the same module without LoRa */
{
    pair();
    const uint8_t fsk[] = { CFG_RADIO, 1, 1 }, us[] = { CFG_REGION, 1, ARISR_US915 }, eu[] = { CFG_REGION, 1, ARISR_EU868 };
    put(0, AHI_SET_CONFIG, us, 3); put(0, AHI_SET_CONFIG, fsk, 3);
    m[0].n_out = 0; put(0, AHI_SAVE, NULL, 0); CHECK(get(0, AHI_ERROR));       /* not allowed there */
    put(0, AHI_SET_CONFIG, eu, 3);
    put(1, AHI_SET_CONFIG, fsk, 3);
    for (int i = 0; i < 2; i++) { m[i].n_out = 0; put(i, AHI_SAVE, NULL, 0); CHECK(get(i, AHI_OK)); }
    run(20000);
    CHECK(m[0].app.running && is_fsk(&m[0].chip[0]) && is_fsk(&m[1].chip[0]));
    uint8_t s[609] = { ARISR_SEND_RELIABLE | ARISR_SEND_TYPED, 0, 1 };
    memcpy(s + 3, m[1].app.mac, 6);
    s[9] = 0; s[10] = 1;
    for (int i = 11; i < 609; i++) s[i] = (uint8_t)(i * 3);
    for (int round = 0; round < 2; round++) {
        corrupt_next = round;
        m[1].n_out = m[0].n_out = 0; put(0, AHI_SEND, s, sizeof s);
        run(3000);
        const ahi_parser_t *p = get(1, AHI_TYPED);
        CHECK(p && p->len == 21 + 598 && p->buf[1] == 1 && p->buf[19] == 0 && p->buf[20] == 1 && !memcmp(p->buf + 21, s + 11, 598));
        p = get(0, AHI_RESULT); CHECK(p && p->buf[2] == 1);
    }
    CHECK(!corrupt_next);
    const ahi_parser_t *p = ask(0, AHI_PEERS, NULL, 0); CHECK(p && p->len == 29 && (int8_t)p->buf[4] == 36 && (int16_t)(p->buf[5] << 8 | p->buf[6]) == -80);
}

static void test_old_config(void)                                              /* stored by the firmware 2.0 */
{
    factory(0, false); provision(0, 0); run(200);
    app_config_t c = m[0].app.cfg;
    CHECK(store_put(&m[0].app.store, 1, &c, APP_CONFIG_V1));
    power_on(0);
    CHECK(m[0].app.running && !m[0].app.cfg.has_admin && !m[0].app.cfg.next_net && m[0].app.cfg.hello_s == c.hello_s);
}

static void test_two_radios(void)
{
    memset(m, 0, sizeof m);
    factory(0, true); provision(0, 1); run(300);
    CHECK(m[0].app.running && m[0].app.radio[1].present && m[0].app.cfg.role == ARISR_ROLE_COURIER);
    CHECK(freq_of(&m[0].chip[0]) != freq_of(&m[0].chip[1]));
    run(120000);
    CHECK(m[0].app.node.stats.tx >= 2 && m[0].chip[1].reg[0x22]);              /* announces itself in both */
}

static void test_no_radio(void)
{
    memset(m, 0, sizeof m);
    factory(0, false); m[0].chip[0].absent = true; provision(0, 0); run(300);
    const ahi_parser_t *p = get(0, AHI_READY); CHECK(p && p->buf[0] == 2);
    CHECK(ask(0, AHI_INFO, NULL, 0));
}

static void test_store_power_loss(void)     /* cut the power after every possible byte */
{
    for (int cut = 0; cut < 1600; cut++) {
        store_t s;
        memset(m, 0, sizeof m); memset(m[0].flash, 0xFF, sizeof m[0].flash);
        m[0].flash_budget = -1;
        store_open(&s, &board.flash, &m[0]);
        uint8_t cfg[92]; memset(cfg, 7, sizeof cfg);
        CHECK(store_put(&s, 1, cfg, sizeof cfg));
        uint32_t v = 0, got = 0; uint8_t back[STORE_MAX_LEN];
        for (; v < 100; v++) CHECK(store_put(&s, 2, &v, 4));
        m[0].flash_budget = cut;
        while (store_put(&s, 2, &v, 4)) v++;                                   /* v - 1 was confirmed, v was not */
        m[0].flash_budget = -1;
        for (int again = 0; again < 2; again++) {
            store_open(&s, &board.flash, &m[0]);
            CHECK(store_get(&s, 2, &got, 4) == 4 && (got == v - 1 || got == v));
            CHECK(store_get(&s, 1, back, sizeof back) == sizeof cfg && !memcmp(back, cfg, sizeof cfg));
            v = 5000; CHECK(store_put(&s, 2, &v, 4)); v++;
        }
    }
}

static void test_host_fuzz(void)
{
    pair();
    srand(3);
    for (int k = 0; k < 300000; k++) {
        if (k % 40 == 0) {                                                     /* valid framing, random content */
            uint8_t d[64], t = (uint8_t)(rand() % 0x32); uint16_t n = (uint16_t)(rand() % 64);
            for (int i = 0; i < n; i++) d[i] = (uint8_t)(rand() % (rand() % 2 ? 256 : 8));
            if (t != AHI_SAVE) put(0, t, d, n);
        } else app_host_byte(&m[0].app, LINK_UART, (uint8_t)rand());
        m[0].n_out = 0;
    }
    memset(&m[0].app.in, 0, sizeof m[0].app.in);
    CHECK(ask(0, AHI_INFO, NULL, 0));
}

int main(void)
{
#define T(f) do { printf("%s\n", #f); fflush(stdout); f(); } while (0)
    T(test_provisioning); T(test_message); T(test_monitor_and_slow_host); T(test_stuck_radio); T(test_reboot_counter);
    T(test_key_by_radio); T(test_old_config); T(test_fsk); T(test_two_radios); T(test_no_radio); T(test_store_power_loss); T(test_host_fuzz);
    printf("all firmware-core tests passed\n");
    return 0;
}
