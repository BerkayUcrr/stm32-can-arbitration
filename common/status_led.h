/**
 * @file    status_led.h
 * @brief   Non-blocking blink patterns for a single GPIO LED.
 */
#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <stdbool.h>
#include <stdint.h>
#include "main.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
    bool          active_low;
    uint8_t       remaining;   /* half-periods left; 0xFF = blink forever */
    uint16_t      on_ms;
    uint16_t      off_ms;
    bool          lit;
    uint32_t      next_ms;
} status_led_t;

static inline void status_led_set(status_led_t *l, bool on)
{
    l->lit = on;
    HAL_GPIO_WritePin(l->port, l->pin, (on != l->active_low) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static inline void status_led_init(status_led_t *l, GPIO_TypeDef *port, uint16_t pin, bool active_low)
{
    l->port = port;
    l->pin = pin;
    l->active_low = active_low;
    l->remaining = 0;
    status_led_set(l, false);
}

/* count = number of flashes, 0 = forever */
static inline void status_led_blink(status_led_t *l, uint8_t count, uint16_t on_ms, uint16_t off_ms)
{
    l->on_ms = on_ms;
    l->off_ms = off_ms;
    l->remaining = (count == 0U) ? 0xFF : (uint8_t)(count * 2U - 1U);
    status_led_set(l, true);
    l->next_ms = HAL_GetTick() + on_ms;
}

static inline void status_led_hold(status_led_t *l, uint16_t ms)
{
    status_led_blink(l, 1, ms, 0);
}

static inline void status_led_update(status_led_t *l)
{
    if (l->remaining == 0U) return;
    if ((int32_t)(HAL_GetTick() - l->next_ms) < 0) return;

    status_led_set(l, !l->lit);
    l->next_ms = HAL_GetTick() + (l->lit ? l->on_ms : l->off_ms);
    if (l->remaining != 0xFF) l->remaining--;
    if (l->remaining == 0U) status_led_set(l, false);
}

#endif /* STATUS_LED_H */
