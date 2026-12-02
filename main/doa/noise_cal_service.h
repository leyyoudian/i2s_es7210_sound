#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t sample_rate, frame_len, fft_size, analog_gain, digital_gain, mic_bias;
    float highpass, lowpass;
} noise_cal_capture_t;

/* Call once after GCC init, before network/audio start. Works without Wi-Fi.
 * NVS flash writes run on a worker, never inside the I2S consumer. */
bool noise_cal_service_init(const noise_cal_capture_t *capture, bool audio_available);
bool noise_cal_service_request(bool cancel);
void noise_cal_service_json(char *out, size_t size);
/* Audio task only. poll BEFORE FFT; feed AFTER the synchronized four FFTs. */
bool noise_cal_service_poll(uint32_t now_ms);
void noise_cal_service_feed(uint32_t now_ms, const float rms[4], bool clipped);
