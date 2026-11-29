#include "led_ws2812_v6.h"
#include "led_effects_config.h"
#include "led_strip_interface.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "esp_heap_caps.h"
#include <stdlib.h>
#include <string.h>

typedef struct {
    led_strip_t base; /* Must be first: public opaque handle points to this base. */
    rmt_channel_handle_t channel;
    rmt_encoder_handle_t encoder;
    uint8_t *grb;
    uint32_t *symbols;
    size_t bytes, symbol_count;
    bool enabled, transmitting;
} v6_strip_t;

static esp_err_t v6_set_pixel(led_strip_t *base, uint32_t index,
                              uint32_t r, uint32_t g, uint32_t b)
{
    v6_strip_t *strip = (v6_strip_t *)base;
    if (index >= strip->bytes / 3) return ESP_ERR_INVALID_ARG;
    strip->grb[index * 3] = (uint8_t)g;
    strip->grb[index * 3 + 1] = (uint8_t)r;
    strip->grb[index * 3 + 2] = (uint8_t)b;
    return ESP_OK;
}

static esp_err_t v6_set_rgbw(led_strip_t *base, uint32_t i,
                            uint32_t r, uint32_t g, uint32_t b, uint32_t w)
{
    (void)base; (void)i; (void)r; (void)g; (void)b; (void)w;
    return ESP_ERR_NOT_SUPPORTED; /* The board has RGB, not RGBW devices. */
}

static esp_err_t v6_wait(v6_strip_t *strip)
{
    if (!strip->transmitting) return ESP_OK;
    esp_err_t err = rmt_tx_wait_all_done(strip->channel, 100);
    if (err == ESP_OK) strip->transmitting = false;
    return err;
}

static esp_err_t v6_refresh(led_strip_t *base)
{
    v6_strip_t *strip = (v6_strip_t *)base;
    /* A previous timeout must finish before rewriting the DMA source. */
    esp_err_t err = v6_wait(strip);
    if (err != ESP_OK) return err;
    size_t n = ws2812_v6_encode(strip->grb, strip->bytes, strip->symbols, strip->symbol_count);
    if (!n) return ESP_ERR_INVALID_SIZE;
    rmt_transmit_config_t tx = {.loop_count = 0, .flags.eot_level = 0};
    err = rmt_transmit(strip->channel, strip->encoder, strip->symbols,
                       n * sizeof(uint32_t), &tx);
    if (err != ESP_OK) return err;
    strip->transmitting = true;
    return v6_wait(strip);
}

static esp_err_t v6_clear(led_strip_t *base)
{
    v6_strip_t *strip = (v6_strip_t *)base;
    memset(strip->grb, 0, strip->bytes);
    return v6_refresh(base);
}

static esp_err_t v6_delete(led_strip_t *base)
{
    v6_strip_t *strip = (v6_strip_t *)base;
    esp_err_t err = v6_wait(strip);
    if (err != ESP_OK) return err;
    if (strip->enabled && (err = rmt_disable(strip->channel)) != ESP_OK) return err;
    if (strip->channel) rmt_del_channel(strip->channel);
    if (strip->encoder) rmt_del_encoder(strip->encoder);
    free(strip->symbols);
    free(strip->grb);
    free(strip);
    return ESP_OK;
}

esp_err_t led_ws2812_v6_new(int gpio, unsigned count, led_strip_handle_t *out)
{
    /* This backend preloads the complete ring waveform. A larger strip needs
     * a correspondingly larger DMA block; don't silently fall back to refills. */
    if (!out || !count || count > (LED_STRIP_DMA_SYMBOLS - 2U) / 24U)
        return ESP_ERR_INVALID_ARG;
    *out = NULL;
    v6_strip_t *strip = calloc(1, sizeof(*strip));
    if (!strip) return ESP_ERR_NO_MEM;
    strip->bytes = count * 3U;
    strip->symbol_count = count * 24U + 2U;
    strip->grb = calloc(strip->bytes, 1);
    strip->symbols = heap_caps_calloc(strip->symbol_count, sizeof(uint32_t),
                                      MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    esp_err_t err = ESP_ERR_NO_MEM;
    if (!strip->grb || !strip->symbols) goto fail;
    /* Hold the line low before RMT takes it, and keep the enabled RMT output
     * low between frames. Avoid repeatedly disconnecting the peripheral. */
    err = gpio_set_direction(gpio, GPIO_MODE_OUTPUT);
    if (err != ESP_OK) goto fail;
    err = gpio_set_level(gpio, 0);
    if (err != ESP_OK) goto fail;
    const rmt_tx_channel_config_t channel = {
        .gpio_num = gpio, .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = WS2812_V6_RESOLUTION_HZ,
        .mem_block_symbols = LED_STRIP_DMA_SYMBOLS,
        .trans_queue_depth = 1, .flags.with_dma = true,
    };
    err = rmt_new_tx_channel(&channel, &strip->channel);
    if (err != ESP_OK) goto fail;
    const rmt_copy_encoder_config_t encoder = {}; /* IDF 5.4 uses an empty config struct. */
    err = rmt_new_copy_encoder(&encoder, &strip->encoder);
    if (err != ESP_OK) goto fail;
    err = rmt_enable(strip->channel);
    if (err != ESP_OK) goto fail;
    strip->enabled = true;
    strip->base = (led_strip_t){.set_pixel = v6_set_pixel, .set_pixel_rgbw = v6_set_rgbw,
                                .refresh = v6_refresh, .clear = v6_clear, .del = v6_delete};
    *out = &strip->base;
    return ESP_OK;
fail:
    v6_delete(&strip->base);
    return err;
}
