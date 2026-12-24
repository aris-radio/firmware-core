/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
/**
 * @file arisr_store.h
 * @brief Power-fail safe key/value log on two flash pages, with wear levelling.
 */
#ifndef ARISR_STORE_H
#define ARISR_STORE_H
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t page_size;
    void (*read)(void *ctx, int page, uint32_t off, void *dst, uint32_t len);
    bool (*erase)(void *ctx, int page);
    bool (*write)(void *ctx, int page, uint32_t off, const void *src, uint32_t len);  /* off and len multiple of 4 */
} store_flash_t;

#define STORE_TAGS    4             /* valid tags: 1..STORE_TAGS-1 */
#define STORE_MAX_LEN 192

typedef struct {
    const store_flash_t *f;
    void *ctx;
    int page;                       /* active page, -1 = none */
    uint32_t gen, end;
    uint32_t at[STORE_TAGS];        /* offset of the newest record of each tag, 0 = none */
    bool dirty;                     /* damaged: compact before appending */
    uint32_t lost;                  /* records that may have been lost by the damage, at most. The next store_put() repairs it */
} store_t;

void store_open(store_t *s, const store_flash_t *f, void *ctx);
int  store_get(const store_t *s, uint8_t tag, void *dst, uint32_t max);     /* length or -1 */
bool store_put(store_t *s, uint8_t tag, const void *src, uint32_t len);
#endif
