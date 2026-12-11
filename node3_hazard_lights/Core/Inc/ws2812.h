/**
 * @file    ws2812.h
 * @brief   WS2812 driver: timer PWM + DMA, non-blocking.
 */
#ifndef WS2812_H
#define WS2812_H

#include <stdbool.h>
#include <stdint.h>
#include "main.h"

#define WS2812_LED_COUNT     4U
#define WS2812_RESET_SLOTS   50U
#define WS2812_BIT_HZ        800000UL
#define WS2812_T1H_NS        800UL
#define WS2812_T0H_NS        400UL

void ws2812_init(TIM_HandleTypeDef *htim, uint32_t channel);
void ws2812_set(uint8_t index, uint8_t r, uint8_t g, uint8_t b);
void ws2812_fill(uint8_t r, uint8_t g, uint8_t b);
bool ws2812_show(void);          /* false while a previous frame is still being sent */
bool ws2812_busy(void);
void ws2812_on_dma_complete(TIM_HandleTypeDef *htim);

#endif /* WS2812_H */
