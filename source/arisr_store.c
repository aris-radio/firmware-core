/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include <string.h>
#include "arisr_store.h"
#include "lib_arisr_crypt.h"

/* Page: magic(4) generation(4) crc(4) records...   Record: tag(1) len(1) crc16(2) data, padded to 4 */
#define MAGIC 0x41524953u
#define HEAD  12u
#define PADDED(l) (((l) + 3u) & ~3u)

static uint16_t rec_crc(uint8_t tag, uint8_t len, const uint8_t *d)
{
    uint8_t b[2 + STORE_MAX_LEN];
    b[0] = tag; b[1] = len;
    memcpy(b + 2, d, len);
    return ARISR_crypt_crc16_calculate(b, 2u + len);
}

static bool page_valid(const store_t *s, int page, uint32_t *gen)
{
    uint32_t h[3];
    s->f->read(s->ctx, page, 0, h, HEAD);
    *gen = h[1];
    return h[0] == MAGIC && h[2] == ~(h[1] ^ MAGIC);
}

static int record(const store_t *s, uint32_t at, uint8_t *tag, uint8_t *d)    /* length, -1 = free, -2 = damaged */
{
    uint8_t h[4];
    if (at + 4 > s->f->page_size) return -1;
    s->f->read(s->ctx, s->page, at, h, 4);
    if (h[0] == 0xFF && h[1] == 0xFF && h[2] == 0xFF && h[3] == 0xFF) return -1;
    if (!h[0] || h[0] >= STORE_TAGS || h[1] > STORE_MAX_LEN || at + 4 + PADDED(h[1]) > s->f->page_size) return -2;
    s->f->read(s->ctx, s->page, at + 4, d, h[1]);
    if (rec_crc(h[0], h[1], d) != (uint16_t)(h[2] << 8 | h[3])) return -2;
    *tag = h[0];
    return h[1];
}

void store_open(store_t *s, const store_flash_t *f, void *ctx)
{
    uint32_t g0, g1;
    uint8_t tag, d[STORE_MAX_LEN];
    int len;
    memset(s, 0, sizeof *s);
    s->f = f; s->ctx = ctx;
    bool v0 = page_valid(s, 0, &g0), v1 = page_valid(s, 1, &g1);
    s->page = v0 && v1 ? ((int32_t)(g1 - g0) > 0) : v1 ? 1 : v0 ? 0 : -1;
    if (s->page < 0) return;
    s->gen = s->page ? g1 : g0;
    s->end = HEAD;
    uint32_t bad = 0;                                          /* words */
    for (uint32_t i = HEAD; i + 4 <= f->page_size; ) {         /* what is behind a damaged record is newer, and must not be lost with it */
        len = record(s, i, &tag, d);
        if (len < 0) { bad += len == -2; i += 4; continue; }
        s->at[tag] = i;
        i += 4 + PADDED((uint32_t)len);
        s->end = i;
    }
    uint32_t h[3];                                             /* the other page may have been the newest one */
    f->read(ctx, !s->page, 0, h, HEAD);
    if (!(s->page ? v0 : v1) && (h[0] & h[1] & h[2]) != 0xFFFFFFFFu) bad += f->page_size / 4;
    s->lost = (bad + 1) / 2;                                   /* the shortest record has two words */
    s->dirty = bad != 0;
}

int store_get(const store_t *s, uint8_t tag, void *dst, uint32_t max)
{
    uint8_t t, d[STORE_MAX_LEN];
    if (s->page < 0 || !tag || tag >= STORE_TAGS || !s->at[tag]) return -1;
    int len = record(s, s->at[tag], &t, d);
    if (len < 0 || (uint32_t)len > max) return -1;
    memcpy(dst, d, (size_t)len);
    return len;
}

static bool append(store_t *s, int page, uint32_t at, uint8_t tag, const uint8_t *d, uint32_t len)
{
    uint8_t b[4 + STORE_MAX_LEN];
    uint16_t c = rec_crc(tag, (uint8_t)len, d);
    memset(b, 0xFF, sizeof b);
    b[0] = tag; b[1] = (uint8_t)len; b[2] = (uint8_t)(c >> 8); b[3] = (uint8_t)c;
    memcpy(b + 4, d, len);
    return s->f->write(s->ctx, page, at, b, 4 + PADDED(len));
}

bool store_put(store_t *s, uint8_t tag, const void *src, uint32_t len)
{
    uint8_t d[STORE_MAX_LEN], check[STORE_MAX_LEN];
    if (!tag || tag >= STORE_TAGS || len > STORE_MAX_LEN) return false;
    uint32_t need = 4 + PADDED(len);

    if (s->page >= 0 && !s->dirty && s->end + need <= s->f->page_size) {
        if (append(s, s->page, s->end, tag, src, len)) {
            uint32_t old = s->at[tag];
            s->at[tag] = s->end;
            s->end += need;
            if (store_get(s, tag, check, sizeof check) == (int)len && !memcmp(check, src, len)) return true;
            s->at[tag] = old;
        }
        s->dirty = true;
    }
    /* Compact into the other page. Its header goes last: until then the old page rules. */
    int to = s->page == 0;
    uint32_t end = HEAD, at[STORE_TAGS] = {0}, h[3] = { MAGIC, s->gen + 1, ~((s->gen + 1) ^ MAGIC) };
    if (!s->f->erase(s->ctx, to)) return false;
    for (uint8_t t = 1; t < STORE_TAGS; t++) {
        const uint8_t *p = d;
        int l = (int)len;
        if (t == tag) p = src;
        else if ((l = store_get(s, t, d, sizeof d)) < 0) continue;
        if (end + 4 + PADDED((uint32_t)l) > s->f->page_size || !append(s, to, end, t, p, (uint32_t)l)) return false;
        at[t] = end;
        end += 4 + PADDED((uint32_t)l);
    }
    if (!s->f->write(s->ctx, to, 0, h, HEAD)) return false;
    s->page = to; s->gen++; s->end = end; s->dirty = false; s->lost = 0;
    memcpy(s->at, at, sizeof at);
    return store_get(s, tag, check, sizeof check) == (int)len && !memcmp(check, src, len);
}
