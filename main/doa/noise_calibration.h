#pragma once
#include "gcc_phat.h"

/* Quiet calibration settings, milliseconds and independent audio frames.
 * No automatic gain changes: profile units require the same capture chain. */
#define NOISE_CAL_PREPARE_MS 3000U
#define NOISE_CAL_MEASURE_MS 15000U
#define NOISE_CAL_TIMEOUT_MS 30000U
#define NOISE_CAL_MIN_FRAMES 500U
#define NOISE_CAL_MAX_RMS .020f  /* Above -34dBFS band RMS: ask for a quieter room. */
#define NOISE_CAL_TRANSIENT_RATIO 3.0f

typedef enum {
    NOISE_CAL_IDLE, NOISE_CAL_PREPARING, NOISE_CAL_MEASURING,
    NOISE_CAL_SAVING, NOISE_CAL_DONE, NOISE_CAL_FAILED, NOISE_CAL_CANCELLED
} noise_cal_stage_t;

typedef struct {
    float power[4][GCC_NOISE_BINS];
    float band_rms[4];
} noise_cal_profile_t;

typedef struct {
    noise_cal_profile_t profile;
    noise_cal_stage_t stage;
    uint32_t started_ms, measuring_ms;
    unsigned accepted, rejected;
    float quiet_rms[4];
} noise_cal_collector_t;

typedef float (*noise_cal_power_reader_t)(void *ctx, unsigned ch, unsigned bin);
void noise_cal_begin(noise_cal_collector_t *cal, uint32_t now_ms);
void noise_cal_feed(noise_cal_collector_t *cal, uint32_t now_ms,
                     const float rms[4], bool clipped,
                     noise_cal_power_reader_t read_power, void *ctx);
unsigned noise_cal_progress(const noise_cal_collector_t *cal, uint32_t now_ms);
bool noise_cal_profile_valid(const noise_cal_profile_t *profile);

/* Debounced active-low BOOT button. Require initial release so holding BOOT
 * through power-up cannot unexpectedly request calibration. One event/press. */
typedef struct {
    uint32_t changed_ms, pressed_ms;
    bool raw_down, stable_down, armed, fired;
} noise_cal_button_t;
bool noise_cal_button_update(noise_cal_button_t *button, bool down, uint32_t now_ms);
