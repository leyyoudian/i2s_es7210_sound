#pragma once
#include <stddef.h>
#include <stdint.h>

/* WS2812B-2020-V6 datasheet V1.4 p5 (Worldsemi / LCSC C52917434):
 * T0H=220..380ns, T0L/T1L=580..1000ns, T1H=580..1000ns,
 * bit cycle >=1250ns; reset >=280us. 20MHz RMT tick =50ns.
 * Generic WS2812 900ns/300ns for bit 1 violates this model's T1L.
 * Datasheet: https://datasheet.lcsc.com/datasheet/pdf/a29e59ba4bc7e47e236b4d50b6c26345.pdf
 */
#define WS2812_V6_RESOLUTION_HZ 20000000U
#define WS2812_V6_ZERO_HIGH_TICKS 6U   /* 300ns */
#define WS2812_V6_ZERO_LOW_TICKS 19U   /* 950ns */
#define WS2812_V6_ONE_HIGH_TICKS 13U   /* 650ns */
#define WS2812_V6_ONE_LOW_TICKS 12U    /* 600ns */
#define WS2812_V6_RESET_HALF_TICKS 3200U /* 2 x 160us =320us */

/* RMT symbol layout: duration0[14:0], level0[15], duration1[30:16],
 * level1[31]. Input bytes are already GRB, transmitted MSB first.
 * Include explicit low reset at BOTH ends; output stays low after completion.
 * Function is platform independent so tests decode the actual wire symbols.
 */
static inline size_t ws2812_v6_encode(const uint8_t *grb, size_t bytes,
                                      uint32_t *symbols, size_t capacity)
{
    if (!grb || !symbols || capacity < 2 || bytes > (capacity - 2) / 8) return 0;
    const uint32_t reset = WS2812_V6_RESET_HALF_TICKS |
                          (WS2812_V6_RESET_HALF_TICKS << 16);
    size_t n = 0;
    symbols[n++] = reset;
    for (size_t i = 0; i < bytes; ++i) {
        for (unsigned bit = 0; bit < 8; ++bit) {
            int one = (grb[i] & (0x80U >> bit)) != 0;
            symbols[n++] = (one ? WS2812_V6_ONE_HIGH_TICKS : WS2812_V6_ZERO_HIGH_TICKS) |
                           (1U << 15) |
                           ((one ? WS2812_V6_ONE_LOW_TICKS : WS2812_V6_ZERO_LOW_TICKS) << 16);
        }
    }
    symbols[n++] = reset;
    return n;
}

#ifdef ESP_PLATFORM
#include "led_strip.h"
/* Board-specific backend. All callers retain the public led_strip API.
 * No changes in managed_components, so dependency updates retain this fix. */
esp_err_t led_ws2812_v6_new(int gpio, unsigned count, led_strip_handle_t *out);
#endif
