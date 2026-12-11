/**
 * @file    ws2812.c
 */
#include "ws2812.h"
#include <string.h>

#define PWM_SLOTS  (24U * WS2812_LED_COUNT + WS2812_RESET_SLOTS)

static TIM_HandleTypeDef *tim;
static uint32_t tim_channel;
static uint16_t duty_one;
static uint16_t duty_zero;
static uint8_t  grb[WS2812_LED_COUNT][3];
static uint16_t pwm[PWM_SLOTS];
static volatile bool busy;
static volatile uint32_t done_at_ms;

static uint32_t apb1_timer_clock(void)
{
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    return ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1) ? pclk1 : 2U * pclk1;
}

void ws2812_init(TIM_HandleTypeDef *htim, uint32_t channel)
{
    tim = htim;
    tim_channel = channel;

    uint32_t clk = apb1_timer_clock() / (htim->Init.Prescaler + 1U);
    uint32_t period = clk / WS2812_BIT_HZ;
    uint32_t clk_mhz = clk / 1000000U;

    __HAL_TIM_SET_AUTORELOAD(htim, period - 1U);
    duty_one  = (uint16_t)(clk_mhz * WS2812_T1H_NS / 1000U);
    duty_zero = (uint16_t)(clk_mhz * WS2812_T0H_NS / 1000U);

    memset(grb, 0, sizeof grb);
    busy = false;
    done_at_ms = HAL_GetTick();
}

void ws2812_set(uint8_t index, uint8_t r, uint8_t g, uint8_t b)
{
    if (index >= WS2812_LED_COUNT) return;
    grb[index][0] = g;
    grb[index][1] = r;
    grb[index][2] = b;
}

void ws2812_fill(uint8_t r, uint8_t g, uint8_t b)
{
    for (uint8_t i = 0; i < WS2812_LED_COUNT; i++) ws2812_set(i, r, g, b);
}

bool ws2812_busy(void)
{
    return busy;
}

bool ws2812_show(void)
{
    if (busy || (HAL_GetTick() - done_at_ms) < 2U) return false;

    uint32_t n = 0;
    for (uint32_t led = 0; led < WS2812_LED_COUNT; led++) {
        for (uint32_t c = 0; c < 3U; c++) {
            for (int8_t bit = 7; bit >= 0; bit--) {
                pwm[n++] = (grb[led][c] & (1U << bit)) ? duty_one : duty_zero;
            }
        }
    }
    while (n < PWM_SLOTS) pwm[n++] = 0;

    busy = true;
    if (HAL_TIM_PWM_Start_DMA(tim, tim_channel, (uint32_t *)pwm, PWM_SLOTS) != HAL_OK) {
        busy = false;
        return false;
    }
    return true;
}

void ws2812_on_dma_complete(TIM_HandleTypeDef *htim)
{
    if (htim != tim) return;
    HAL_TIM_PWM_Stop_DMA(tim, tim_channel);
    done_at_ms = HAL_GetTick();
    busy = false;
}
