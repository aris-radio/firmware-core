/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
/**
 * @file port_nrf52840.c
 * @brief board_t for the RAK4631 (nRF52840 with an SX1262), and its start-up. No SDK: the few registers that it uses are here,
 *        with the names of the nRF52840 Product Specification.
 *
 * It starts at 0x26000, behind the SoftDevice that the board brings and that is not used, so that the UF2 bootloader stays.
 * Host: UART1 of the board, 115200 baud, RX P0.15 and TX P0.16.
 */
#include <string.h>
#include "arisr_app.h"

#define BOARD_ID 5
#define R32(a) (*(volatile uint32_t *)(uintptr_t)(a))

/* Cortex-M4 */
#define SYST_CSR   R32(0xE000E010)
#define SYST_RVR   R32(0xE000E014)
#define SYST_CVR   R32(0xE000E018)
#define NVIC_ISER0 R32(0xE000E100)
#define NVIC_ICER0 R32(0xE000E180)
#define NVIC_ICER1 R32(0xE000E184)
#define SCB_VTOR   R32(0xE000ED08)
#define SCB_AIRCR  R32(0xE000ED0C)

/* Peripherals */
#define CLOCK(o)   R32(0x40000000 + (o))
#define UART(o)    R32(0x40002000 + (o))
#define WDT(o)     R32(0x40010000 + (o))
#define NVMC(o)    R32(0x4001E000 + (o))
#define SPI(o)     R32(0x40023000 + (o))                        /* SPI2 */
#define FICR(o)    R32(0x10000000 + (o))
#define GPIO(p, o) R32(((p) < 32 ? 0x50000000 : 0x50000300) + (o))
enum { OUTSET = 0x508, OUTCLR = 0x50C, IN = 0x510, PIN_CNF = 0x700 };
enum { TASKS_HFCLKSTART = 0x000, EVENTS_HFCLKSTARTED = 0x100 };
enum { TASKS_STARTRX = 0x000, TASKS_STARTTX = 0x008, EVENTS_RXDRDY = 0x108, EVENTS_TXDRDY = 0x11C, EVENTS_ERROR = 0x124, INTENSET = 0x304, ERRORSRC = 0x480,
       UART_ENABLE = 0x500, PSELTXD = 0x50C, PSELRXD = 0x514, UART_RXD = 0x518, UART_TXD = 0x51C, BAUDRATE = 0x524, UART_CONFIG = 0x56C };
enum { EVENTS_READY = 0x108, SPI_ENABLE = 0x500, PSELSCK = 0x508, PSELMOSI = 0x50C, PSELMISO = 0x510, SPI_RXD = 0x518, SPI_TXD = 0x51C, FREQUENCY = 0x524, SPI_CONFIG = 0x554 };
enum { NVMC_READY = 0x400, NVMC_CONFIG = 0x504, ERASEPAGE = 0x508 };
enum { WDT_START = 0x000, WDT_CRV = 0x504, WDT_RREN = 0x508, WDT_CONFIG = 0x50C, WDT_RR0 = 0x600 };

/* Pins: 32 + n is P1.n */
enum { NSS = 32 + 10, SCK = 32 + 11, MOSI = 32 + 12, MISO = 32 + 13, BUSY = 32 + 14, DIO1 = 32 + 15, NRST = 32 + 6, RADIO_ON = 32 + 5,
       LED_GREEN = 32 + 3, LED_BLUE = 32 + 4, HOST_RX = 15, HOST_TX = 16 };
enum { CNF_IN = 0, CNF_OUT = 1, CNF_OFF = 2, CNF_UP = 3 << 2, CNF_DOWN = 1 << 2 };

#define STORE_PAGE 4096u
#define STORE_ADDR(p) (0xF2000u + (uint32_t)(p) * STORE_PAGE)  /* the last two before the bootloader: loading another version keeps them */

#define TX_RING (AHI_FRAME(AHI_MAX) + 64)
#define RX_RING 4096
static volatile uint16_t rx_in, rx_out, tx_in, tx_out;
static uint16_t tx_new;                                        /* written, but its frame is not complete */
static volatile bool tx_busy;
static uint8_t rx[RX_RING], tx[TX_RING];
static volatile uint32_t ms;
static app_t app;

static void irq_off(void) { __asm volatile ("cpsid i" ::: "memory"); }
static void irq_on(void)  { __asm volatile ("cpsie i" ::: "memory"); }
static void barrier(void) { __asm volatile ("dsb\n isb" ::: "memory"); }

static void pin(int p, uint32_t cnf) { GPIO(p, PIN_CNF + 4u * ((uint32_t)p & 31)) = cnf; }
static void out(int p, bool on) { GPIO(p, on ? OUTSET : OUTCLR) = 1u << (p & 31); }
static bool in(int p) { return GPIO(p, IN) >> (p & 31) & 1; }

/* ---- interrupts: only move bytes ---- */

static void SysTick_Handler(void) { ms++; }

static void tx_next(void)
{
    tx_busy = tx_in != tx_out;
    if (!tx_busy) return;
    UART(UART_TXD) = tx[tx_out];
    tx_out = (uint16_t)((tx_out + 1) % TX_RING);
}

static void UART0_Handler(void)
{
    while (UART(EVENTS_RXDRDY)) {
        UART(EVENTS_RXDRDY) = 0;                               /* before reading: the next byte raises it again */
        uint8_t b = (uint8_t)UART(UART_RXD);
        uint16_t n = (uint16_t)((rx_in + 1) % RX_RING);
        if (n != rx_out) { rx[rx_in] = b; rx_in = n; }         /* if not, the CRC of the frame will reject it */
    }
    if (UART(EVENTS_ERROR)) { UART(EVENTS_ERROR) = 0; UART(ERRORSRC) = UART(ERRORSRC); }
    if (UART(EVENTS_TXDRDY)) { UART(EVENTS_TXDRDY) = 0; tx_next(); }
    barrier();                                                 /* the events are down before the interrupt ends */
}

/* ---- board_t ---- */

static void b_select(void *c, int r, bool on) { (void)c; (void)r; out(NSS, !on); }

static uint8_t b_xfer(void *c, uint8_t v)
{
    (void)c;
    SPI(EVENTS_READY) = 0;
    SPI(SPI_TXD) = v;
    while (!SPI(EVENTS_READY)) { }
    return (uint8_t)SPI(SPI_RXD);
}

static void b_reset(void *c, int r, bool on) { (void)c; (void)r; out(NRST, !on); pin(NRST, on ? CNF_OUT : CNF_IN); }
static uint32_t b_millis(void *c) { (void)c; return ms; }
static void b_delay(void *c, uint32_t t) { for (uint32_t from = b_millis(c); ms - from <= t; ) { } }
static bool b_dio0(void *c, int r) { (void)c; (void)r; return in(DIO1); }
static bool b_busy(void *c, int r) { (void)c; (void)r; return in(BUSY); }

static void b_read(void *c, int p, uint32_t o, void *d, uint32_t n) { (void)c; memcpy(d, (const void *)(uintptr_t)(STORE_ADDR(p) + o), n); }

static void nvmc(uint32_t mode) { NVMC(NVMC_CONFIG) = mode; barrier(); }
static void nvmc_wait(void) { while (!(NVMC(NVMC_READY) & 1)) { } }

static bool b_erase(void *c, int p)
{
    (void)c;
    nvmc(2);
    NVMC(ERASEPAGE) = STORE_ADDR(p);
    nvmc_wait();
    nvmc(0);
    for (uint32_t i = 0; i < STORE_PAGE; i += 4) if (R32(STORE_ADDR(p) + i) != 0xFFFFFFFFu) return false;
    return true;
}

static bool b_write(void *c, int p, uint32_t o, const void *src, uint32_t n)
{
    (void)c;
    nvmc(1);
    for (uint32_t i = 0; i < n; i += 4) {
        uint32_t w;
        memcpy(&w, (const uint8_t *)src + i, 4);
        R32(STORE_ADDR(p) + o + i) = w;
        nvmc_wait();
    }
    nvmc(0);
    return !memcmp((const void *)(uintptr_t)(STORE_ADDR(p) + o), src, n);
}

/* The other link of app_t, an SPI slave, is not on this board: what goes to it is lost */
static size_t b_space(void *c, int l) { (void)c; return l == LINK_UART ? (size_t)((tx_out + TX_RING - tx_new - 1) % TX_RING) : TX_RING; }

static void b_link_write(void *c, int l, const uint8_t *d, size_t n)
{
    (void)c;
    if (l != LINK_UART) return;
    while (n--) { tx[tx_new] = *d++; tx_new = (uint16_t)((tx_new + 1) % TX_RING); }
}

static void b_link_send(void *c, int l)
{
    (void)c; (void)l;
    irq_off();
    tx_in = tx_new;
    if (!tx_busy) tx_next();
    irq_on();
}

static void b_led(void *c, int led, bool on) { (void)c; if (led != LED_RX) out(led == LED_STATUS ? LED_GREEN : LED_BLUE, on); }
static void b_reboot(void *c) { (void)c; barrier(); SCB_AIRCR = 0x05FA0004; for (;;) { } }

static void b_uid(void *c, uint8_t uid[12])                    /* DEVICEID (64 bits, random) and the first word of DEVICEADDR */
{
    (void)c;
    const uint32_t id[3] = { FICR(0x060), FICR(0x064), FICR(0x0A4) };
    memcpy(uid, id, 12);
}

static const board_t board = {
    .bus = { b_select, b_xfer, b_reset, b_delay, b_busy }, .flash = { STORE_PAGE, b_read, b_erase, b_write },
    .n_radios = 1, .board_id = BOARD_ID, .millis = b_millis, .dio0 = b_dio0, .link_space = b_space,
    .link_write = b_link_write, .link_send = b_link_send, .led = b_led, .reboot = b_reboot, .uid = b_uid
};

/* ---- start-up ---- */

static void peripherals(void)
{
    SYST_RVR = 64000 - 1; SYST_CVR = 0; SYST_CSR = 7;          /* 64 MHz: a tick each millisecond */
    CLOCK(EVENTS_HFCLKSTARTED) = 0;
    CLOCK(TASKS_HFCLKSTART) = 1;                               /* the crystal: the one inside may be 6 % away */
    while (!CLOCK(EVENTS_HFCLKSTARTED) && ms < 20) { }

    out(NSS, true); pin(NSS, CNF_OUT);
    pin(BUSY, CNF_IN | CNF_UP);
    pin(DIO1, CNF_IN | CNF_DOWN);
    out(RADIO_ON, true); pin(RADIO_ON, CNF_OUT);
    out(LED_GREEN, false); pin(LED_GREEN, CNF_OUT);
    out(LED_BLUE, false); pin(LED_BLUE, CNF_OUT);

    /* Master, mode 0, 4 MHz. MISO pulled up: without a radio it reads 0xFF */
    out(SCK, false); pin(SCK, CNF_OUT);
    out(MOSI, false); pin(MOSI, CNF_OUT);
    pin(MISO, CNF_IN | CNF_UP);
    SPI(PSELSCK) = SCK; SPI(PSELMOSI) = MOSI; SPI(PSELMISO) = MISO;
    SPI(FREQUENCY) = 0x40000000;
    SPI(SPI_CONFIG) = 0;
    SPI(SPI_ENABLE) = 1;

    out(HOST_TX, true); pin(HOST_TX, CNF_OUT);
    pin(HOST_RX, CNF_IN | CNF_UP);
    UART(PSELTXD) = HOST_TX; UART(PSELRXD) = HOST_RX;
    UART(BAUDRATE) = 0x01D7E000;                               /* 115200 */
    UART(UART_CONFIG) = 0;
    UART(UART_ENABLE) = 4;
    UART(INTENSET) = 1u << 2 | 1u << 7 | 1u << 9;              /* RXDRDY, TXDRDY, ERROR */
    NVIC_ISER0 = 1u << 2;
    UART(TASKS_STARTTX) = 1;
    UART(TASKS_STARTRX) = 1;

    WDT(WDT_CONFIG) = 1;                                       /* it counts while the CPU sleeps */
    WDT(WDT_CRV) = 26 * 32768;
    WDT(WDT_RREN) = 1;
    WDT(WDT_START) = 1;
}

int main(void)
{
    peripherals();
    app_init(&app, &board, NULL);

    for (;;) {
        WDT(WDT_RR0) = 0x6E524635;
        while (rx_out != rx_in) {
            uint8_t b = rx[rx_out];
            rx_out = (uint16_t)((rx_out + 1) % RX_RING);
            app_host_byte(&app, LINK_UART, b);
        }
        if (app_poll(&app)) {
            irq_off();                                         /* WFI still wakes up on a masked interrupt */
            if (rx_in == rx_out) __asm volatile ("dsb\n wfi");
            irq_on();
        }
    }
}

typedef void (*vector_t)(void);
extern uint32_t _estack, _sidata, _sdata, _edata, _sbss, _ebss;
extern const vector_t vectors[16 + 48];

void Reset_Handler(void)
{
    irq_off();
    NVIC_ICER0 = NVIC_ICER1 = 0xFFFFFFFFu;                      /* whatever the bootloader left */
    SCB_VTOR = (uint32_t)(uintptr_t)vectors;                   /* the SoftDevice does not see our interrupts */
    for (uint32_t *d = &_sdata, *s = &_sidata; d < &_edata; ) *d++ = *s++;
    for (uint32_t *d = &_sbss; d < &_ebss; ) *d++ = 0;
    irq_on();
    main();
    for (;;) { }
}

static void Fault_Handler(void) { b_reboot(NULL); }

__attribute__((section(".isr_vector"), used)) const vector_t vectors[16 + 48] = {
    (vector_t)&_estack, Reset_Handler, Fault_Handler, Fault_Handler, Fault_Handler, Fault_Handler, Fault_Handler, [15] = SysTick_Handler,
    [16 + 2] = UART0_Handler
};
