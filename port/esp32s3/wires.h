/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
/**
 * @file wires.h
 * @brief The wires between the chip and the radio. wires_spi.c: the ones of the board. wires_emulated.c: a serial port to a model
 *        of the radio, because the emulator of Espressif has neither the pins nor the SPI.
 */
#ifndef ARISR_WIRES_H
#define ARISR_WIRES_H
#include <stdbool.h>
#include <stdint.h>

void    wires_init(void);
void    wires_select(bool on);                                 /* NSS, on = low */
uint8_t wires_xfer(uint8_t out);
void    wires_reset(bool on);                                  /* NRESET, on = low */
bool    wires_busy(void);
bool    wires_dio1(void);
#endif
