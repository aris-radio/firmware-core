/*
 * Copyright (C) 2025-2026 - ARIS Alliance
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
/**
 * @file port_stm32.c
 * @brief Board support for both ARIS boards. The pin map is the same on STM32F103 and STM32F411.
 *
 * HAL for clocks, pins and flash; registers for SPI and USART, which are identical in both families.
 */
#if defined(STM32F103xB)
#include "stm32f1xx_hal.h"
#define BOARD_ID 1
#define SPI1_DIV (SPI_CR1_BR_1)                                /* 72 MHz / 8  = 9 MHz */
#define STORE_PAGE 1024u
#define STORE_ADDR(p) (0x0800F800u + (uint32_t)(p) * 1024u)    /* last 2 KB of a 64 KB part */
#define RX_RING 1024
#elif defined(STM32F411xE)
#include "stm32f4xx_hal.h"
#define BOARD_ID 4
#define SPI1_DIV (SPI_CR1_BR_1 | SPI_CR1_BR_0)                 /* 96 MHz / 16 = 6 MHz */
#define STORE_PAGE 16384u
#define STORE_ADDR(p) (0x08040000u + (uint32_t)(p) * 0x20000u) /* sectors 6 and 7 */
#define RX_RING 4096
#else
#error "Unsupported MCU"
#endif
#include <string.h>
#include "arisr_app.h"

#define TX_RING (AHI_FRAME(AHI_MAX) + 64)
#ifndef HOST_BAUD
#define HOST_BAUD 115200u
#endif

typedef struct { GPIO_TypeDef *port; uint16_t pin; } pin_t;
static const pin_t NSS[2] = { { GPIOA, GPIO_PIN_4 }, { GPIOA, GPIO_PIN_2 } };
static const pin_t RST[2] = { { GPIOA, GPIO_PIN_3 }, { GPIOA, GPIO_PIN_1 } };
static const pin_t DIO0[2] = { { GPIOB, GPIO_PIN_0 }, { GPIOB, GPIO_PIN_1 } };
#define BUSY     GPIOB, GPIO_PIN_5                              /* of an SX126x as radio 1. It is DIO1 on the boards with an SX127x, which is not used */
#define BUTTON   GPIOA, GPIO_PIN_0
#define HOST_IRQ GPIOB, GPIO_PIN_10

typedef struct {
    volatile uint16_t rx_in, rx_out, tx_in, tx_out;
    uint16_t tx_new;                                           /* written, but its frame is not complete */
    volatile uint32_t rx_lost;
    uint8_t rx[RX_RING], tx[TX_RING];
} ring_t;
static ring_t ring[LINKS];
static app_t app;

/* ---- interrupts: only move bytes ---- */

static void rx_push(ring_t *r, uint8_t b)
{
    uint16_t n = (uint16_t)((r->rx_in + 1) % RX_RING);
    if (n == r->rx_out) r->rx_lost++;                          /* the CRC of the frame will reject it */
    else { r->rx[r->rx_in] = b; r->rx_in = n; }
}
static int tx_pop(ring_t *r)
{
    if (r->tx_in == r->tx_out) return -1;
    uint8_t b = r->tx[r->tx_out];
    r->tx_out = (uint16_t)((r->tx_out + 1) % TX_RING);
    return b;
}

void USART1_IRQHandler(void)
{
    uint32_t s = USART1->SR;
    if (s & (USART_SR_RXNE | USART_SR_ORE)) {                  /* reading DR also clears ORE, FE and NE */
        uint8_t b = (uint8_t)USART1->DR;
        if (s & USART_SR_RXNE) rx_push(&ring[LINK_UART], b);
    }
    if ((USART1->CR1 & USART_CR1_TXEIE) && (s & USART_SR_TXE)) {
        int b = tx_pop(&ring[LINK_UART]);
        if (b < 0) USART1->CR1 &= ~USART_CR1_TXEIE;
        else USART1->DR = (uint8_t)b;
    }
}

/* Slave: every byte clocked by the host brings one and takes the next one out. */
void SPI2_IRQHandler(void)
{
    ring_t *r = &ring[LINK_SPI];
    uint32_t s = SPI2->SR;
    if (s & SPI_SR_RXNE) {
        uint8_t in = (uint8_t)SPI2->DR;
        int out = tx_pop(r);
        SPI2->DR = out < 0 ? 0 : (uint8_t)out;
        rx_push(r, in);
        if (out < 0) HAL_GPIO_WritePin(HOST_IRQ, GPIO_PIN_RESET);
    }
    if (s & SPI_SR_OVR) { (void)SPI2->DR; (void)SPI2->SR; }
}

#if defined(STM32F411xE)
void SysTick_Handler(void) { HAL_IncTick(); }
#endif

/* ---- board_t ---- */

static void b_select(void *c, int r, bool on) { (void)c; HAL_GPIO_WritePin(NSS[r].port, NSS[r].pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET); }

static uint8_t b_xfer(void *c, uint8_t v)
{
    (void)c;
    while (!(SPI1->SR & SPI_SR_TXE)) { }
    *(volatile uint8_t *)&SPI1->DR = v;
    while (!(SPI1->SR & SPI_SR_RXNE)) { }
    v = *(volatile uint8_t *)&SPI1->DR;
    while (SPI1->SR & SPI_SR_BSY) { }                          /* NSS must not rise before the last clock */
    return v;
}

static void gpio(GPIO_TypeDef *port, uint32_t pins, uint32_t mode, uint32_t pull, uint32_t speed)
{
    GPIO_InitTypeDef g = { .Pin = pins, .Mode = mode, .Pull = pull, .Speed = speed };
#if defined(STM32F411xE)
    if (mode == GPIO_MODE_AF_PP) g.Alternate = port == GPIOA && (pins & (GPIO_PIN_9 | GPIO_PIN_10)) ? GPIO_AF7_USART1 : GPIO_AF5_SPI1; /* SPI2 is AF5 too */
#endif
    HAL_GPIO_Init(port, &g);
}

static void b_reset(void *c, int r, bool on)
{
    (void)c;
    HAL_GPIO_WritePin(RST[r].port, RST[r].pin, GPIO_PIN_RESET);
    gpio(RST[r].port, RST[r].pin, on ? GPIO_MODE_OUTPUT_PP : GPIO_MODE_INPUT, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);
}

static void b_delay(void *c, uint32_t ms) { (void)c; HAL_Delay(ms); }
static uint32_t b_millis(void *c) { (void)c; return HAL_GetTick(); }
static bool b_dio0(void *c, int r) { (void)c; return HAL_GPIO_ReadPin(DIO0[r].port, DIO0[r].pin) == GPIO_PIN_SET; }

static bool b_busy(void *c, int r) { (void)c; return r || HAL_GPIO_ReadPin(BUSY) == GPIO_PIN_SET; }     /* radio 2 has no such wire */

static void b_read(void *c, int p, uint32_t o, void *d, uint32_t n) { (void)c; memcpy(d, (const void *)(STORE_ADDR(p) + o), n); }

static bool b_erase(void *c, int p)
{
    (void)c;
    uint32_t bad;
#if defined(STM32F103xB)
    FLASH_EraseInitTypeDef e = { .TypeErase = FLASH_TYPEERASE_PAGES, .Banks = FLASH_BANK_1, .PageAddress = STORE_ADDR(p), .NbPages = 1 };
#else
    FLASH_EraseInitTypeDef e = { .TypeErase = FLASH_TYPEERASE_SECTORS, .Sector = p ? FLASH_SECTOR_7 : FLASH_SECTOR_6, .NbSectors = 1, .VoltageRange = FLASH_VOLTAGE_RANGE_3 };
#endif
    HAL_FLASH_Unlock();
    HAL_StatusTypeDef s = HAL_FLASHEx_Erase(&e, &bad);
    HAL_FLASH_Lock();
    return s == HAL_OK;
}

static bool b_write(void *c, int p, uint32_t o, const void *src, uint32_t n)
{
    (void)c;
    HAL_StatusTypeDef s = HAL_OK;
    HAL_FLASH_Unlock();
    for (uint32_t i = 0; i < n && s == HAL_OK; i += 4) {
        uint32_t w;
        memcpy(&w, (const uint8_t *)src + i, 4);
        s = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, STORE_ADDR(p) + o + i, w);
    }
    HAL_FLASH_Lock();
    return s == HAL_OK;
}

static size_t b_space(void *c, int l)
{
    (void)c;
    ring_t *r = &ring[l];
    return (size_t)((r->tx_out + TX_RING - r->tx_new - 1) % TX_RING);
}

static void b_link_write(void *c, int l, const uint8_t *d, size_t n)
{
    (void)c;
    ring_t *r = &ring[l];
    uint16_t in = r->tx_new;
    while (n--) { r->tx[in] = *d++; in = (uint16_t)((in + 1) % TX_RING); }
    r->tx_new = in;
}

/* Whole frames only: a host that clocks the SPI faster than we write would find filler in the middle */
static void b_link_send(void *c, int l)
{
    (void)c;
    ring_t *r = &ring[l];
    __disable_irq();
    r->tx_in = r->tx_new;
    if (l == LINK_UART) USART1->CR1 |= USART_CR1_TXEIE;
    else HAL_GPIO_WritePin(HOST_IRQ, GPIO_PIN_SET);
    __enable_irq();
}

static void b_led(void *c, int led, bool on)
{
    (void)c;
    if (led == LED_STATUS) HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
    else HAL_GPIO_WritePin(GPIOB, led == LED_TX ? GPIO_PIN_8 : GPIO_PIN_9, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void b_reboot(void *c) { (void)c; NVIC_SystemReset(); }
static void b_uid(void *c, uint8_t uid[12]) { (void)c; memcpy(uid, (const void *)UID_BASE, 12); }

static const board_t board = {
    .bus = { b_select, b_xfer, b_reset, b_delay, b_busy }, .flash = { STORE_PAGE, b_read, b_erase, b_write },
    .n_radios = 2, .board_id = BOARD_ID, .millis = b_millis, .dio0 = b_dio0, .link_space = b_space,
    .link_write = b_link_write, .link_send = b_link_send, .led = b_led, .reboot = b_reboot, .uid = b_uid
};

/* ---- start-up ---- */

static bool clocks(bool crystal)
{
    RCC_OscInitTypeDef o = { .OscillatorType = crystal ? RCC_OSCILLATORTYPE_HSE : RCC_OSCILLATORTYPE_HSI };
    RCC_ClkInitTypeDef k = { .ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2,
                             .SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK, .AHBCLKDivider = RCC_SYSCLK_DIV1,
                             .APB1CLKDivider = RCC_HCLK_DIV2, .APB2CLKDivider = RCC_HCLK_DIV1 };
    if (crystal) o.HSEState = RCC_HSE_ON;
    else { o.HSIState = RCC_HSI_ON; o.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT; }
    o.PLL.PLLState = RCC_PLL_ON;
#if defined(STM32F103xB)
    o.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    o.PLL.PLLSource = crystal ? RCC_PLLSOURCE_HSE : RCC_PLLSOURCE_HSI_DIV2;
    o.PLL.PLLMUL = crystal ? RCC_PLL_MUL9 : RCC_PLL_MUL16;     /* 72 or 64 MHz */
    return HAL_RCC_OscConfig(&o) == HAL_OK && HAL_RCC_ClockConfig(&k, FLASH_LATENCY_2) == HAL_OK;
#else
    __HAL_RCC_PWR_CLK_ENABLE();
    PWR->CR |= PWR_CR_VOS;                                     /* scale 1 */
    o.PLL.PLLSource = crystal ? RCC_PLLSOURCE_HSE : RCC_PLLSOURCE_HSI;
    o.PLL.PLLM = crystal ? HSE_VALUE / 1000000 : 16;
    o.PLL.PLLN = 384; o.PLL.PLLP = RCC_PLLP_DIV4; o.PLL.PLLQ = 8;   /* 96 MHz */
    return HAL_RCC_OscConfig(&o) == HAL_OK && HAL_RCC_ClockConfig(&k, FLASH_LATENCY_3) == HAL_OK;
#endif
}

static void peripherals(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE();
#if defined(STM32F103xB)
    __HAL_RCC_AFIO_CLK_ENABLE();
#endif
    __HAL_RCC_SPI1_CLK_ENABLE(); __HAL_RCC_SPI2_CLK_ENABLE(); __HAL_RCC_USART1_CLK_ENABLE();

    for (int r = 0; r < 2; r++) {
        HAL_GPIO_WritePin(NSS[r].port, NSS[r].pin, GPIO_PIN_SET);
        gpio(NSS[r].port, NSS[r].pin, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_HIGH);
        gpio(DIO0[r].port, DIO0[r].pin, GPIO_MODE_INPUT, GPIO_PULLDOWN, GPIO_SPEED_FREQ_LOW);
    }
    gpio(BUSY, GPIO_MODE_INPUT, GPIO_PULLUP, GPIO_SPEED_FREQ_LOW);     /* not connected = always busy = there is no SX126x */
    gpio(GPIOA, GPIO_PIN_0, GPIO_MODE_INPUT, GPIO_PULLUP, GPIO_SPEED_FREQ_LOW);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    gpio(GPIOC, GPIO_PIN_13, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);
    gpio(GPIOB, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_LOW);

    /* SPI1 master, mode 0, 8 bits, software NSS. MISO pulled up: an empty socket reads 0xFF. */
    gpio(GPIOA, GPIO_PIN_5 | GPIO_PIN_7, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_HIGH);
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI1_DIV;
    SPI1->CR1 |= SPI_CR1_SPE;

    /* SPI2 slave, mode 0, NSS in hardware */
    gpio(GPIOB, GPIO_PIN_14, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_HIGH);
#if defined(STM32F103xB)
    gpio(GPIOA, GPIO_PIN_6, GPIO_MODE_INPUT, GPIO_PULLUP, GPIO_SPEED_FREQ_HIGH);
    gpio(GPIOB, GPIO_PIN_12, GPIO_MODE_INPUT, GPIO_PULLUP, GPIO_SPEED_FREQ_HIGH);
    gpio(GPIOB, GPIO_PIN_13 | GPIO_PIN_15, GPIO_MODE_INPUT, GPIO_PULLDOWN, GPIO_SPEED_FREQ_HIGH);
    gpio(GPIOA, GPIO_PIN_10, GPIO_MODE_INPUT, GPIO_PULLUP, GPIO_SPEED_FREQ_HIGH);
#else
    gpio(GPIOA, GPIO_PIN_6, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_SPEED_FREQ_HIGH);
    gpio(GPIOB, GPIO_PIN_12, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_SPEED_FREQ_HIGH);
    gpio(GPIOB, GPIO_PIN_13 | GPIO_PIN_15, GPIO_MODE_AF_PP, GPIO_PULLDOWN, GPIO_SPEED_FREQ_HIGH);
    gpio(GPIOA, GPIO_PIN_10, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_SPEED_FREQ_HIGH);
#endif
    SPI2->CR2 = SPI_CR2_RXNEIE | SPI_CR2_ERRIE;
    SPI2->CR1 = SPI_CR1_SPE;
    SPI2->DR = 0;

    gpio(GPIOA, GPIO_PIN_9, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_SPEED_FREQ_HIGH);
    uint32_t pclk = HAL_RCC_GetPCLK2Freq();
    USART1->BRR = (pclk + HOST_BAUD / 2) / HOST_BAUD;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    HAL_NVIC_SetPriority(SPI2_IRQn, 0, 0);                     /* the host clock does not wait */
    HAL_NVIC_SetPriority(USART1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(SPI2_IRQn);
    HAL_NVIC_EnableIRQ(USART1_IRQn);

    IWDG->KR = 0xCCCC;                                         /* 26 s: longer than erasing a sector */
    IWDG->KR = 0x5555;
    IWDG->PR = 6;
    IWDG->RLR = 0xFFF;
    IWDG->KR = 0xAAAA;
}

int main(void)
{
    uint32_t pressed = 0;
    bool sent = true;                                          /* ignores a button held during start-up */

    HAL_Init();
    if (!clocks(true)) clocks(false);                          /* works without the 8 MHz crystal too */
    peripherals();
    app_init(&app, &board, NULL);

    for (;;) {
        IWDG->KR = 0xAAAA;
        for (int l = 0; l < LINKS; l++) {
            ring_t *r = &ring[l];
            while (r->rx_out != r->rx_in) {
                uint8_t b = r->rx[r->rx_out];
                r->rx_out = (uint16_t)((r->rx_out + 1) % RX_RING);
                app_host_byte(&app, l, b);
            }
        }
        if (HAL_GPIO_ReadPin(BUTTON) == GPIO_PIN_SET) { pressed = HAL_GetTick(); sent = false; }
        else if (!sent && HAL_GetTick() - pressed > 30) { sent = true; app_button(&app); }

        if (app_poll(&app)) {
            __disable_irq();                                   /* WFI still wakes up on a masked interrupt */
            if (ring[0].rx_in == ring[0].rx_out && ring[1].rx_in == ring[1].rx_out) __WFI();
            __enable_irq();
        }
    }
}
