/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "arisr_host.h"
#include "lib_arisr_crypt.h"

/* CRC-16-CCITT over head(3) + payload, incremental to avoid a second buffer */
static uint16_t crc_more(uint16_t crc, const uint8_t *d, uint32_t n)
{
    while (n--) crc = (uint16_t)(crc << 8) ^ crc16_table[(uint8_t)(crc >> 8) ^ *d++];
    return crc;
}

bool ahi_feed(ahi_parser_t *p, uint8_t b)
{
    switch (p->state) {
    case 0:
        if (b == AHI_SOF) { p->state = 1; p->at = 0; }
        return false;
    case 1:
        p->head[p->at++] = b;
        if (p->at < 3) return false;
        p->len = (uint16_t)(p->head[0] << 8 | p->head[1]);
        p->type = p->head[2];
        p->at = 0;
        if (p->len < 1 || p->len - 1 > AHI_MAX) { p->state = 0; p->too_long = p->len > 1; return false; }
        p->len--;
        p->state = p->len ? 2 : 3;
        return false;
    case 2:
        p->buf[p->at++] = b;
        if (p->at == p->len) { p->at = 0; p->state = 3; }
        return false;
    default:
        p->crc[p->at++] = b;
        if (p->at < 2) return false;
        p->state = 0;
        uint16_t c = crc_more(crc_more(CRC16_INITIAL_VALUE, p->head, 3), p->buf, p->len);
        return p->crc[0] == (uint8_t)(c >> 8) && p->crc[1] == (uint8_t)c;
    }
}
