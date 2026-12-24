/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include <string.h>
#include "arisr_app.h"
#include "lib_arisr_crypt.h"

enum { TAG_CONFIG = 1, TAG_COUNTER = 2 };
#define TX_TIMEOUT_MS 15000            /* the longest chunk (SF12) takes 9 s */
#define TROUBLE_MS    60000            /* so long without being able to send or receive anything, and it is reset */
#define RETRY_MS      30000            /* a module without radio looks for it again */

/* ---- output towards the host ---- */

typedef struct { app_t *a; uint16_t crc; bool ok; } out_t;

static void raw(out_t *o, const void *d, size_t n)
{
    const uint8_t *p = d;
    if (!o->ok || !n) return;
    for (size_t i = 0; i < n; i++) o->crc = (uint16_t)(o->crc << 8) ^ crc16_table[(uint8_t)(o->crc >> 8) ^ p[i]];
    o->a->b->link_write(o->a->ctx, o->a->link, d, n);
}

/* A frame is written completely or not at all: the host never sees half of it. */
static out_t begin(app_t *a, uint8_t type, size_t len)
{
    out_t o = { a, CRC16_INITIAL_VALUE, a->b->link_space(a->ctx, a->link) >= AHI_FRAME(len) };
    if (!o.ok) { a->lost++; return o; }
    const uint8_t sof = AHI_SOF, h[3] = { (uint8_t)((len + 1) >> 8), (uint8_t)(len + 1), type };
    a->b->link_write(a->ctx, a->link, &sof, 1);
    raw(&o, h, 3);
    return o;
}

static void end(out_t *o)
{
    const uint8_t c[2] = { (uint8_t)(o->crc >> 8), (uint8_t)o->crc };
    if (!o->ok) return;
    o->a->b->link_write(o->a->ctx, o->a->link, c, 2);
    if (o->a->b->link_send) o->a->b->link_send(o->a->ctx, o->a->link);
}

static void report(app_t *a, uint8_t type, const void *d, size_t n) { out_t o = begin(a, type, n); raw(&o, d, n); end(&o); }
static void ok(app_t *a, uint8_t cmd) { report(a, AHI_OK, &cmd, 1); }
static void error(app_t *a, uint8_t cmd, ARISR_ERR e) { uint8_t b[2] = { cmd, (uint8_t)e }; report(a, AHI_ERROR, b, 2); }

static uint8_t *be(uint8_t *p, uint32_t v, int n) { while (n--) *p++ = (uint8_t)(v >> (8 * n)); return p; }
static uint32_t rd(const uint8_t *p, int n) { uint32_t v = 0; while (n--) v = v << 8 | *p++; return v; }

/* ---- callbacks of the network layer ---- */

static int radio_of(const app_t *a, uint8_t net) { return a->radio[1].present && net == 1 ? 1 : 0; }

static void flash_led(app_t *a, int led, uint32_t ms)
{
    a->b->led(a->ctx, led, true);
    a->led_off[led] = a->b->millis(a->ctx) + ms;
    if (!a->led_off[led]) a->led_off[led] = 1;
}

static void chunk_report(app_t *a, uint8_t dir, int radio, int16_t rssi, int8_t snr, const uint8_t *d, size_t n)
{
    if (!a->monitor) return;
    uint8_t h[5] = { dir, (uint8_t)radio, (uint8_t)((uint16_t)rssi >> 8), (uint8_t)rssi, (uint8_t)snr };
    out_t o = begin(a, AHI_CHUNK, sizeof h + n);
    raw(&o, h, sizeof h);
    raw(&o, d, n);
    end(&o);
}

/* A radio that says that it is busy, or refuses a chunk. It is normal once: what counts is that nothing else happens for a long time */
static void trouble(app_t *a, int r)
{
    uint32_t now = a->b->millis(a->ctx);
    if (!a->care[r].trouble || now - a->care[r].last > TROUBLE_MS / 4) a->care[r].since = now;
    a->care[r].trouble = true;
    a->care[r].last = now;
}

static bool on_send(void *ctx, uint8_t net, const uint8_t *buf, size_t len)
{
    app_t *a = ctx;
    int r = radio_of(a, net);
    if (!radio_send(&a->radio[r], buf, len)) { trouble(a, r); return false; }
    a->tx_radio = (int8_t)r;
    a->care[r].trouble = false;
    a->care[r].sending = true;
    a->care[r].due = a->b->millis(a->ctx) + TX_TIMEOUT_MS;
    flash_led(a, LED_TX, 60);
    chunk_report(a, 1, r, 0, 0, buf, len);
    return true;
}

static bool on_busy(void *ctx, uint8_t net)
{
    app_t *a = ctx;
    int r = radio_of(a, net);
    if (!radio_busy(&a->radio[r])) return false;
    trouble(a, r);
    return true;
}

static uint32_t on_random(void *ctx)               /* only for back-off jitter, never for keys or nonces */
{
    app_t *a = ctx;
    a->rng ^= a->rng << 13; a->rng ^= a->rng >> 17; a->rng ^= a->rng << 5;
    return a->rng;
}

static bool on_reserve(void *ctx, uint32_t limit)   /* never backwards: SAVE may have stored a higher one just before the restart */
{
    app_t *a = ctx;
    uint32_t have;
    if (store_get(&a->store, TAG_COUNTER, &have, sizeof have) == sizeof have && have >= limit) return true;
    return store_put(&a->store, TAG_COUNTER, &limit, sizeof limit);
}

static void on_message(void *ctx, const arisr_msg_t *m)
{
    app_t *a = ctx;
    if (m->admin) {                                            /* answered from app_poll(), with less stack in use */
        if (!m->authenticated || a->admin.len || m->len > sizeof a->admin.buf) return;
        memcpy(a->admin.buf, m->data, m->len);
        memcpy(a->admin.from, m->origin, 6);
        a->admin.len = (uint8_t)m->len;
        a->admin_net = m->net;
        return;
    }
    uint8_t h[21] = { m->net, m->authenticated, m->hops }, n = m->typed ? 21 : 19;
    memcpy(h + 3, m->origin_net, 4);
    memcpy(h + 7, m->origin, 6);
    memcpy(h + 13, m->dest, 6);
    be(h + 19, m->type, 2);
    out_t o = begin(a, m->typed ? AHI_TYPED : AHI_MESSAGE, (size_t)n + m->len);
    raw(&o, h, n);
    raw(&o, m->data, m->len);
    end(&o);
}

static void on_event(void *ctx, const arisr_evt_t *e)
{
    app_t *a = ctx;
    uint8_t b[9];
    if (e->type == ARISR_EVT_SENT || e->type == ARISR_EVT_FAILED) {
        be(b, (uint32_t)e->handle, 2);
        b[2] = e->type == ARISR_EVT_SENT;
        report(a, AHI_RESULT, b, 3);
    } else if (e->type == ARISR_EVT_ROUTE || e->type == ARISR_EVT_PEER) {
        const arisr_peer_t *p = arisr_node_route(&a->node, e->net, e->mac, a->b->millis(a->ctx));
        b[0] = e->net;
        memcpy(b + 1, e->mac, 6);
        b[7] = p != NULL;
        b[8] = p ? p->metric : ARISR_METRIC_INF;
        report(a, AHI_PEER, b, 9);
    } else if (e->type == ARISR_EVT_KEY) a->key_changed = (uint8_t)(e->net + 1);
}

static const arisr_ops_t node_ops = { on_send, on_busy, on_random, on_reserve, on_message, on_event };

/* ---- configuration ---- */

static void defaults(app_config_t *c)              /* no network and no key: the radio stays off until provisioned */
{
    memset(c, 0, sizeof *c);
    c->version = 1;
    c->relay = 1;
    c->region = ARISR_EU868;
    c->sf = 7;
    c->power = 14;
    c->hello_s = 60;
}

/* What each radio uses: the second one, its own settings or those of the first */
typedef struct { const arisr_region_t *region; uint8_t sf; bool fsk; } profile_t;
static profile_t profile(const app_config_t *c, int radio)
{
    profile_t p = { arisr_region(c->region), c->sf, c->radio == 1 };
    if (radio && c->region_b) p.region = arisr_region((uint8_t)(c->region_b - 1));
    if (radio && c->sf_b) p.sf = c->sf_b;
    if (radio && c->radio_b) p.fsk = c->radio_b == 2;
    return p;
}

static bool allowed(const profile_t *p)
{
    if (p->fsk) return p->region->bw_hz <= 250000;             /* FCC: 500 kHz or hopping */
    return !p->region->dwell_ms || arisr_airtime_us(p->sf, p->region->bw_hz, p->region->cr, 255) <= p->region->dwell_ms * 1000u;
}

static ARISR_ERR set_item(app_config_t *c, uint8_t id, const uint8_t *v, uint8_t n)
{
    static const uint8_t size[] = { [CFG_ROLE] = 1, [CFG_RELAY] = 1, [CFG_LEGACY] = 1, [CFG_REGION] = 1, [CFG_SF] = 1, [CFG_POWER] = 1,
                                    [CFG_HELLO_S] = 2, [CFG_POSITION] = 8, [CFG_MAC] = 6, [CFG_FREQ_A] = 4, [CFG_FREQ_B] = 4 };
    if (id == CFG_NET_A || id == CFG_NET_B) {
        int i = id - CFG_NET_A;
        if (c->next_net == i + 1) c->next_net = 0;
        if (n == 0) { if (c->n_nets > i) c->n_nets = (uint8_t)i; return kARISR_OK; }
        if ((n != 4 && n != 20) || i > c->n_nets) return kARISR_ERR_INVALID_ARGUMENT;
        memcpy(c->net_id[i], v, 4);
        memset(c->net_key[i], 0, 16);
        c->net_public[i] = n == 4;
        if (n == 20) memcpy(c->net_key[i], v + 4, 16);
        if (c->n_nets == i) c->n_nets++;
        return kARISR_OK;
    }
    if (id == CFG_ADMIN) {
        if (n != 0 && n != 16) return kARISR_ERR_INVALID_ARGUMENT;
        memset(c->admin_key, 0, 16);
        memcpy(c->admin_key, v, n);
        c->has_admin = n != 0;
        c->serial[0] = c->serial[1] = 0;
        return kARISR_OK;
    }
    if (id == CFG_RADIO) {
        if (n != 1 || v[0] > 1) return kARISR_ERR_INVALID_ARGUMENT;
        c->radio = v[0];
        return kARISR_OK;
    }
    if (id == CFG_RADIO_B || id == CFG_REGION_B || id == CFG_SF_B) {
        uint8_t *to = id == CFG_RADIO_B ? &c->radio_b : id == CFG_REGION_B ? &c->region_b : &c->sf_b;
        if (n == 0) { *to = 0; return kARISR_OK; }
        if (n != 1 || (id == CFG_RADIO_B && v[0] > 1) || (id == CFG_REGION_B && !arisr_region(v[0])) || (id == CFG_SF_B && (v[0] < 7 || v[0] > 12)))
            return kARISR_ERR_INVALID_ARGUMENT;
        *to = (uint8_t)(id == CFG_SF_B ? v[0] : v[0] + 1);
        return kARISR_OK;
    }
    if (id == 0 || id > CFG_FREQ_B || n != size[id]) return kARISR_ERR_INVALID_ARGUMENT;
    switch (id) {
    case CFG_ROLE:   if (v[0] > ARISR_ROLE_COURIER) return kARISR_ERR_ROLE; c->role = v[0]; break;
    case CFG_RELAY:  c->relay = v[0] != 0; break;
    case CFG_LEGACY: c->legacy = v[0] != 0; break;
    case CFG_REGION: if (!arisr_region(v[0])) return kARISR_ERR_INVALID_ARGUMENT; c->region = v[0]; break;
    case CFG_SF:     if (v[0] < 7 || v[0] > 12) return kARISR_ERR_INVALID_ARGUMENT; c->sf = v[0]; break;
    case CFG_POWER:  if (v[0] < 2 || v[0] > 20) return kARISR_ERR_INVALID_ARGUMENT; c->power = (int8_t)v[0]; break;
    case CFG_HELLO_S: if (rd(v, 2) < 5) return kARISR_ERR_INVALID_ARGUMENT; c->hello_s = (uint16_t)rd(v, 2); break;
    case CFG_POSITION: c->lat_e7 = (int32_t)rd(v, 4); c->lon_e7 = (int32_t)rd(v + 4, 4); break;
    case CFG_MAC:    if (v[0] & 1) return kARISR_ERR_NULL_ORIGIN; memcpy(c->mac, v, 6); c->has_mac = 1; break;
    default: {
        uint32_t f = rd(v, 4);
        if (f && (f < 137000000u || f > 1020000000u)) return kARISR_ERR_INVALID_ARGUMENT;
        c->freq[id - CFG_FREQ_A] = f;
    } }
    return kARISR_OK;
}

static void get_config(app_t *a)
{
    const app_config_t *c = &a->edit;
    uint8_t b[96], *p = b;
#define ITEM(id, n) (*p++ = (id), *p++ = (n))
    ITEM(CFG_ROLE, 1); *p++ = c->role;
    ITEM(CFG_RELAY, 1); *p++ = c->relay;
    ITEM(CFG_LEGACY, 1); *p++ = c->legacy;
    ITEM(CFG_REGION, 1); *p++ = c->region;
    ITEM(CFG_SF, 1); *p++ = c->sf;
    ITEM(CFG_POWER, 1); *p++ = (uint8_t)c->power;
    ITEM(CFG_HELLO_S, 2); p = be(p, c->hello_s, 2);
    ITEM(CFG_POSITION, 8); p = be(be(p, (uint32_t)c->lat_e7, 4), (uint32_t)c->lon_e7, 4);
    for (int i = 0; i < 2; i++) { ITEM(CFG_FREQ_A + i, 4); p = be(p, c->freq[i], 4); }
    for (int i = 0; i < c->n_nets; i++) { ITEM(CFG_NET_A + i, 4); memcpy(p, c->net_id[i], 4); p += 4; }   /* never the key */
    ITEM(CFG_ADMIN, 1); *p++ = c->has_admin;
    ITEM(CFG_RADIO, 1); *p++ = c->radio;
    if (c->radio_b) { ITEM(CFG_RADIO_B, 1); *p++ = (uint8_t)(c->radio_b - 1); }
    if (c->region_b) { ITEM(CFG_REGION_B, 1); *p++ = (uint8_t)(c->region_b - 1); }
    if (c->sf_b) { ITEM(CFG_SF_B, 1); *p++ = c->sf_b; }
#undef ITEM
    report(a, AHI_GET_CONFIG | 0x80, b, (size_t)(p - b));
}

static bool start_radio(app_t *a)
{
    const app_config_t *c = &a->cfg;
    const profile_t of[2] = { profile(c, 0), profile(c, 1) };
    const arisr_region_t *g = of[0].region, *g2 = of[1].region;
    arisr_node_cfg_t n = { .role = (arisr_role_t)c->role, .relay = c->relay, .accept_legacy = c->legacy, .n_nets = c->n_nets,
                           .lat_e7 = c->lat_e7, .lon_e7 = c->lon_e7, .hello_ms = c->hello_s * 1000u, .sf = c->sf };
    uint32_t counter = 0;
    if (!g || !g2 || !c->n_nets) return false;
    n.bw_hz = g->bw_hz;
    n.cr = g->cr;
    n.duty_permille = g->duty_permille;
    if (c->radio) n.phy = &arisr_phy_fsk50;
    memcpy(n.mac, a->mac, 6);
    for (int i = 0; i < c->n_nets; i++) {
        memcpy(n.nets[i].id, c->net_id[i], 4);
        memcpy(n.nets[i].key, c->net_key[i], 16);
        n.nets[i].is_public = c->net_public[i];
    }
    for (int i = 0; i < a->b->n_radios && i < 2; i++) {
        const arisr_region_t *q = of[i].region;
        radio_cfg_t r = { c->freq[i] ? c->freq[i] : q->freq_hz, q->bw_hz, of[i].sf, q->cr, c->power < q->eirp_dbm ? c->power : q->eirp_dbm, ARISR_SYNC_WORD, q->duty_permille > 10, of[i].fsk };
        radio_init(&a->radio[i], &a->b->bus, a->ctx, i, &r);
    }
    if (!a->radio[0].present) return false;
    a->link_b = (arisr_link_t){ of[1].sf, g2->cr, g2->bw_hz, g2->duty_permille, of[1].fsk ? &arisr_phy_fsk50 : NULL, g2 != g };
    if (a->radio[1].present && c->n_nets > 1) n.link_b = &a->link_b;
    store_get(&a->store, TAG_COUNTER, &counter, sizeof counter);
    if (arisr_node_init(&a->node, &n, &node_ops, a, counter, a->b->millis(a->ctx)) != kARISR_OK) return false;
    if (c->next_net) arisr_node_next_key(&a->node, (uint8_t)(c->next_net - 1), c->next_key);
    return true;
}

enum { STATE_RUNNING, STATE_UNPROVISIONED, STATE_NO_RADIO };
static uint8_t state(const app_t *a) { return a->running ? STATE_RUNNING : !a->cfg.n_nets ? STATE_UNPROVISIONED : STATE_NO_RADIO; }

void app_init(app_t *a, const board_t *b, void *ctx)
{
    uint8_t uid[12];
    memset(a, 0, sizeof *a);
    a->b = b;
    a->ctx = ctx;
    a->tx_radio = -1;
    store_open(&a->store, &b->flash, ctx);
    if (store_get(&a->store, TAG_CONFIG, &a->cfg, sizeof a->cfg) < (int)APP_CONFIG_V1 || a->cfg.version != 1) defaults(&a->cfg);
    a->edit = a->cfg;

    b->uid(ctx, uid);
    uint8_t digest[16];
    arisr_cmac((const uint8_t *)"ARISR-DEVICE-MAC", uid, sizeof uid, digest);
    if (a->cfg.has_mac) memcpy(a->mac, a->cfg.mac, 6);
    else {
        memcpy(a->mac, digest, 6);
        a->mac[0] = (uint8_t)((a->mac[0] & 0xFC) | 0x02);      /* unicast, locally administered */
    }
    uint32_t c = 0;
    store_get(&a->store, TAG_COUNTER, &c, sizeof c);
    if (a->store.lost && c) {                                  /* the newest one may be among what was damaged: a counter is never used twice */
        c += a->store.lost * ARISR_COUNTER_BLOCK;
        store_put(&a->store, TAG_COUNTER, &c, sizeof c);
    }
    memcpy(&a->rng, digest + 8, 4);
    a->rng ^= c * 2654435761u;
    if (!a->rng) a->rng = 1;
    a->running = start_radio(a);
    a->retry_at = b->millis(ctx) + RETRY_MS;
    uint8_t s = state(a);
    for (int l = LINKS - 1; l >= 0; l--) { a->link = l; report(a, AHI_READY, &s, 1); }     /* ends on the UART */
}

/* ---- keys by radio ---- */

static ARISR_ERR next_key(app_t *a, uint8_t net, const uint8_t key[16])
{
    app_config_t *both[2] = { &a->cfg, &a->edit };
    ARISR_ERR e = a->running ? arisr_node_next_key(&a->node, net, key) : kARISR_ERR_ROLE;
    if (e == kARISR_OK && a->node.alt_for == net + 1 && !a->node.alt_old)      /* otherwise it is the current one */
        for (int i = 0; i < 2; i++) { both[i]->next_net = (uint8_t)(net + 1); memcpy(both[i]->next_key, key, 16); }
    return e;
}

/* After SAVE and before the restart, what counts is what the host has just saved */
static bool save_running(app_t *a) { return store_put(&a->store, TAG_CONFIG, a->reboot_at ? &a->edit : &a->cfg, sizeof a->cfg); }

/* Order: 1 net_id(4) key(16). Answer: 0x81 ARISR_ERR */
static void admin_poll(app_t *a)
{
    if (a->key_changed) {
        uint8_t i = (uint8_t)(a->key_changed - 1), old[16];
        a->key_changed = 0;
        memcpy(old, a->cfg.net_key[i], 16);
        memcpy(a->cfg.net_key[i], a->node.cfg.nets[i].key, 16);
        if (!memcmp(a->edit.net_key[i], old, 16)) memcpy(a->edit.net_key[i], a->cfg.net_key[i], 16);
        a->cfg.next_net = a->edit.next_net = 0;
        memset(a->cfg.next_key, 0, 16);
        memset(a->edit.next_key, 0, 16);
        save_running(a);                                       /* if it fails, the next boot has both keys and changes again */
    }
    if (!a->admin.len) return;

    uint8_t *m = a->admin.buf, *b = m + 6;
    size_t len = a->admin.len;
    uint64_t serial;
    a->admin.len = 0;
    if (a->cfg.has_admin && arisr_admin_open(a->cfg.admin_key, false, a->mac, m, len, &serial) == 21 && b[0] == 1) {
        if (serial <= ((uint64_t)a->cfg.serial[0] << 32 | a->cfg.serial[1])) return;       /* an old order, recorded */
        ARISR_ERR e = kARISR_ERR_NOT_SAME_ID;
        uint8_t answer[2] = { 0x81 }, out[2 + ARISR_ADMIN_EXTRA];
        for (uint8_t i = 0; i < a->cfg.n_nets; i++) if (!memcmp(a->cfg.net_id[i], b + 1, 4)) { e = next_key(a, i, b + 5); break; }
        a->cfg.serial[0] = a->edit.serial[0] = (uint32_t)(serial >> 32);
        a->cfg.serial[1] = a->edit.serial[1] = (uint32_t)serial;
        if (!save_running(a)) e = kARISR_ERR_NO_RESOURCES;
        answer[1] = (uint8_t)e;
        size_t n = arisr_admin_seal(a->cfg.admin_key, true, a->mac, serial, answer, 2, out);
        arisr_node_send(&a->node, a->admin_net, (const uint8_t (*)[6])a->admin.from, 1, out, (uint16_t)n, ARISR_SEND_RELIABLE | ARISR_SEND_ADMIN, a->b->millis(a->ctx));
        a->next_poll = a->b->millis(a->ctx);
    } else if (a->order.on && !memcmp(a->admin.from, a->order.mac, 6) && arisr_admin_open(a->order.key, true, a->order.mac, m, len, &serial) == 2 &&
               serial == a->order.serial && b[0] == 0x81) {
        uint8_t r[7];
        memcpy(r, a->order.mac, 6);
        r[6] = b[1];
        memset(&a->order, 0, sizeof a->order);
        report(a, AHI_KEY_RESULT, r, 7);
    }
}

/* ---- commands ---- */

static void info(app_t *a)
{
    const arisr_region_t *g = arisr_region(a->cfg.region);
    uint8_t b[40], *p = b;
    *p++ = a->b->board_id;
    *p++ = state(a);
    *p++ = ARISR_VER_3;
    *p++ = a->cfg.role;
    memcpy(p, a->mac, 6); p += 6;
    *p++ = a->cfg.region;
    *p++ = a->cfg.radio ? 0 : a->cfg.sf;
    p = be(p, a->cfg.freq[0] ? a->cfg.freq[0] : g ? g->freq_hz : 0, 4);
    p = be(p, a->cfg.radio ? 167000 : g ? g->bw_hz : 0, 4);
    *p++ = (uint8_t)(a->radio[0].present | a->radio[1].present << 1);
    p = be(p, ARISR_MAX_MSG, 2);
    memcpy(p, ARISR_FW_VERSION, sizeof ARISR_FW_VERSION - 1);
    p += sizeof ARISR_FW_VERSION - 1;
    report(a, AHI_INFO | 0x80, b, (size_t)(p - b));
}

static void peers(app_t *a)
{
    enum { N = 29 };
    uint32_t now = a->b->millis(a->ctx);
    int count = 0;
    for (int i = 0; i < ARISR_MAX_PEERS; i++) count += a->node.peers[i].used;
    out_t o = begin(a, AHI_PEERS | 0x80, (size_t)count * N);
    for (int i = 0; i < ARISR_MAX_PEERS; i++) {
        const arisr_peer_t *q = &a->node.peers[i];
        uint8_t b[N], *p = b;
        if (!q->used) continue;
        bool up = arisr_node_route(&a->node, q->net, q->mac, now) != NULL;
        *p++ = q->net;
        *p++ = (uint8_t)(up | q->neighbour << 1 | q->authenticated << 2);
        *p++ = q->role;
        *p++ = up ? q->metric : ARISR_METRIC_INF;
        *p++ = (uint8_t)q->snr;
        p = be(p, (uint16_t)q->rssi, 2);
        p = be(p, q->srtt > 65535 ? 65535 : q->srtt, 2);
        memcpy(p, q->mac, 6); p += 6;
        memcpy(p, q->next, 6); p += 6;
        p = be(p, (uint32_t)q->lat_e7, 4);
        be(p, (uint32_t)q->lon_e7, 4);
        raw(&o, b, N);
    }
    end(&o);
}

static void command(app_t *a)
{
    const uint8_t *d = a->in.buf;
    uint16_t n = a->in.len;
    uint8_t cmd = a->in.type, b[2];
    uint32_t now = a->b->millis(a->ctx), now_counter = 0;
    int h;

    switch (cmd) {
    case AHI_INFO: info(a); return;
    case AHI_GET_CONFIG: get_config(a); return;
    case AHI_SET_CONFIG: {
        app_config_t c = a->edit;                              /* all or nothing */
        uint32_t floor = a->counter_floor;
        ARISR_ERR e = n ? kARISR_OK : kARISR_ERR_INVALID_ARGUMENT;
        for (uint16_t i = 0; i < n && e == kARISR_OK; i = (uint16_t)(i + 2 + d[i + 1])) {
            if (i + 2 > n || i + 2 + d[i + 1] > n) e = kARISR_ERR_TRUNCATED;
            else if (d[i] == CFG_COUNTER && d[i + 1] == 4) floor = rd(d + i + 2, 4);
            else e = set_item(&c, d[i], d + i + 2, d[i + 1]);
            if (e != kARISR_OK) break;
        }
        if (e != kARISR_OK) { error(a, cmd, e); return; }
        a->edit = c;
        a->counter_floor = floor;
        ok(a, cmd);
        return;
    }
    case AHI_SAVE:
        if (a->edit.role == ARISR_ROLE_COURIER && a->edit.n_nets < 2) { error(a, cmd, kARISR_ERR_ROLE); return; }
        const profile_t pa = profile(&a->edit, 0), pb = profile(&a->edit, 1);
        if (!allowed(&pa) || !allowed(&pb)) { error(a, cmd, kARISR_ERR_INVALID_ARGUMENT); return; }
        h = store_get(&a->store, TAG_COUNTER, &now_counter, sizeof now_counter);
        if ((h < 0 || now_counter < a->counter_floor) && !store_put(&a->store, TAG_COUNTER, &a->counter_floor, 4)) { error(a, cmd, kARISR_ERR_NO_RESOURCES); return; }
        if (!store_put(&a->store, TAG_CONFIG, &a->edit, sizeof a->edit)) { error(a, cmd, kARISR_ERR_NO_RESOURCES); return; }
        ok(a, cmd);
        a->reboot_at = now + 100;
        if (!a->reboot_at) a->reboot_at = 1;
        return;
    case AHI_MONITOR:
        if (n != 1) break;
        a->monitor = d[0] != 0;
        ok(a, cmd);
        return;
    case AHI_STATS: {
        uint8_t s[sizeof(arisr_stats_t)], *p = s;
        const uint32_t *v = (const uint32_t *)&a->node.stats;
        for (size_t i = 0; i < sizeof(arisr_stats_t) / 4; i++) p = be(p, v[i], 4);
        report(a, cmd | 0x80, s, sizeof s);
        return;
    }
    case AHI_PEERS: peers(a); return;
    case AHI_SEND:
        if (n < 3 || n < 3 + 6 * d[2] || !d[2]) break;
        if (!a->running) { error(a, cmd, kARISR_ERR_ROLE); return; }
        h = arisr_node_send(&a->node, d[1], (const uint8_t (*)[6])(d + 3), d[2], d + 3 + 6 * d[2], (uint16_t)(n - 3 - 6 * d[2]),
                            d[0] & (ARISR_SEND_RELIABLE | ARISR_SEND_URGENT | ARISR_SEND_TYPED), now);
        goto sent;
    case AHI_SEND_COURIER:
        if (n < 11) break;
        if (!a->running) { error(a, cmd, kARISR_ERR_ROLE); return; }
        h = arisr_node_send_courier(&a->node, d[0], d + 1, d + 5, d + 11, (uint16_t)(n - 11), now);
        goto sent;
    case AHI_SET_KEY: {                                        /* mac(6) admin_key(16) serial(6) net key(16) */
        const uint8_t *key = d + 29;
        if (n != 45 || d[28] >= a->cfg.n_nets || a->cfg.net_public[d[28]]) break;
        if (!a->running) { error(a, cmd, kARISR_ERR_ROLE); return; }
        if (!memcmp(d, a->mac, 6)) {
            uint8_t r[7];
            memcpy(r, a->mac, 6);
            r[6] = (uint8_t)next_key(a, d[28], key);
            if (!r[6] && !save_running(a)) r[6] = kARISR_ERR_NO_RESOURCES;
            b[0] = b[1] = 0xFF;
            report(a, cmd | 0x80, b, 2);
            report(a, AHI_KEY_RESULT, r, 7);
            return;
        }
        uint8_t body[21] = { 1 }, out[21 + ARISR_ADMIN_EXTRA];
        memcpy(body + 1, a->cfg.net_id[d[28]], 4);
        memcpy(body + 5, key, 16);
        a->order.on = true;
        memcpy(a->order.mac, d, 6);
        memcpy(a->order.key, d + 6, 16);
        a->order.serial = (uint64_t)rd(d + 22, 2) << 32 | rd(d + 24, 4);
        size_t len = arisr_admin_seal(a->order.key, false, a->order.mac, a->order.serial, body, sizeof body, out);
        h = arisr_node_send(&a->node, d[28], (const uint8_t (*)[6])a->order.mac, 1, out, (uint16_t)len, ARISR_SEND_RELIABLE | ARISR_SEND_ADMIN, now);
        goto sent;
    }
    case AHI_USE_KEY:
        if (n != 1 || !a->running || arisr_node_use_next_key(&a->node, d[0], now) != kARISR_OK) break;
        a->next_poll = now;
        ok(a, cmd);
        return;
    sent:
        if (h < 0) { error(a, cmd, (ARISR_ERR)-h); return; }
        be(b, (uint32_t)h, 2);
        report(a, cmd | 0x80, b, 2);
        a->next_poll = now;
        return;
    default: break;
    }
    error(a, cmd, kARISR_ERR_INVALID_ARGUMENT);
}

void app_host_byte(app_t *a, int link, uint8_t byte)
{
    uint32_t now = a->b->millis(a->ctx);
    if (link != a->in_link || now - a->in_at > 300) a->in.state = 0;    /* half a frame does not swallow the next one */
    a->in_link = link;
    a->in_at = now;
    if (ahi_feed(&a->in, byte)) {
        a->link = link;                                        /* answer and report where the host is */
        command(a);
    } else if (a->in.too_long) {
        a->in.too_long = false;
        a->link = link;
        error(a, a->in.type, kARISR_ERR_BUFFER_OVERFLOW);
    }
}

void app_button(app_t *a)                          /* field test without a host: "who hears me?" */
{
    static const uint8_t text[] = "ARISR button";
    if (a->running) arisr_node_send(&a->node, 0, &ARISR_BROADCAST, 1, text, sizeof text - 1, 0, a->b->millis(a->ctx));
    a->next_poll = a->b->millis(a->ctx);
}

/* The message goes to the host before the chunk that brought it: if there is no room for both, the monitor loses */
static void received(app_t *a, int r, uint32_t now)
{
    uint8_t seen[ARISR_MTU];
    if (a->monitor) memcpy(seen, a->pkt.data, a->pkt.len);     /* it is decrypted in place */
    arisr_node_rx(&a->node, a->pkt.data, a->pkt.len, a->pkt.rssi, a->pkt.snr, now);
    chunk_report(a, 0, r, a->pkt.rssi, a->pkt.snr, seen, a->pkt.len);
}

bool app_poll(app_t *a)
{
    uint32_t now = a->b->millis(a->ctx);
    bool idle = true;

    if (a->reboot_at && (int32_t)(now - a->reboot_at) >= 0) { a->reboot_at = 0; a->b->reboot(a->ctx); return true; }
    for (int i = 0; i < 3; i++)
        if (a->led_off[i] && (int32_t)(now - a->led_off[i]) >= 0) { a->led_off[i] = 0; a->b->led(a->ctx, i, false); }
    if ((int32_t)(now - a->blink) >= 0) {                      /* 2 s = fine, 0.5 s = not provisioned, 0.2 s = no radio */
        static const uint16_t period[] = { 2000, 500, 200 };
        flash_led(a, LED_STATUS, 50);
        a->blink = now + period[state(a)];
    }
    if (!a->running) {
        if (state(a) != STATE_NO_RADIO || (int32_t)(now - a->retry_at) < 0) return true;
        a->running = start_radio(a);
        a->retry_at = a->next_poll = a->b->millis(a->ctx);
        a->retry_at += RETRY_MS;
        const uint8_t s = state(a);
        if (a->running) report(a, AHI_READY, &s, 1);
        return true;
    }

    for (int r = 0; r < 2; r++) {
        if (!a->radio[r].present || (!a->b->dio0(a->ctx, r) && !radio_streaming(&a->radio[r]))) continue;
        radio_event_t what = radio_service(&a->radio[r], &a->pkt);
        if (what == RADIO_NONE && radio_streaming(&a->radio[r])) continue;       /* looked at again within 1 ms */
        idle = false;
        switch (what) {
        case RADIO_TX_DONE:
            a->care[r].sending = a->care[r].trouble = false;
            if (a->tx_radio == r) { a->tx_radio = -1; arisr_node_tx_done(&a->node, now); }
            break;
        case RADIO_RX_DONE:
            a->care[r].trouble = false;
            flash_led(a, LED_RX, 60);
            received(a, r, now);
            break;
        default: break;
        }
        a->next_poll = now;
    }
    for (int i = 0; i < 2; i++) {                              /* the chip hung or was reset by a brown-out */
        radio_t *r = &a->radio[i];
        bool late = a->care[i].sending && (int32_t)(now - a->care[i].due) >= 0;
        bool deaf = a->care[i].trouble && a->care[i].last - a->care[i].since >= TROUBLE_MS;
        if (!r->present || (!late && !deaf)) continue;
        const radio_cfg_t c = r->cfg;
        memset(&a->care[i], 0, sizeof a->care[i]);
        if (!radio_init(r, &a->b->bus, a->ctx, i, &c)) { a->b->reboot(a->ctx); return true; }
        if (a->tx_radio == i) { a->tx_radio = -1; arisr_node_tx_done(&a->node, now); }
        a->next_poll = now;
    }
    if ((int32_t)(now - a->next_poll) >= 0) a->next_poll = now + arisr_node_poll(&a->node, now);
    admin_poll(a);
    return idle;
}
