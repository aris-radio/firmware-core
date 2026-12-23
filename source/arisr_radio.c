/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include <string.h>
#include "arisr_radio.h"

static const radio_driver_t *const DRIVER[] = { NULL, &sx127x_driver, &sx126x_driver };

bool radio_init(radio_t *r, const radio_bus_t *bus, void *ctx, int index, const radio_cfg_t *cfg)
{
    memset(r, 0, sizeof *r);
    r->bus = bus; r->ctx = ctx; r->index = index; r->cfg = *cfg;
    if (!cfg->fsk && (cfg->sf < 7 || cfg->sf > 12 || cfg->cr < 5 || cfg->cr > 8)) return false;
    bus->select(ctx, index, false);
    for (int chip = CHIP_SX127X; chip <= CHIP_SX126X; chip++) {
        bus->reset(ctx, index, true);                           /* again for each one: the questions of a driver confuse the other chip */
        bus->delay_ms(ctx, 2);
        bus->reset(ctx, index, false);
        bus->delay_ms(ctx, 6);
        r->chip = (radio_chip_t)chip;
        if (DRIVER[chip]->init(r)) return r->present = true;
    }
    r->chip = CHIP_NONE;
    return false;
}

bool radio_send(radio_t *r, const uint8_t *data, size_t len)
{
    return r->present && !r->transmitting && len && len <= 255 && DRIVER[r->chip]->send(r, data, len);
}
radio_event_t radio_service(radio_t *r, radio_packet_t *p) { return r->present ? DRIVER[r->chip]->service(r, p) : RADIO_NONE; }
bool radio_busy(radio_t *r) { return r->present && (r->transmitting || DRIVER[r->chip]->busy(r)); }
void radio_sleep(radio_t *r) { if (r->present) DRIVER[r->chip]->sleep(r); }
