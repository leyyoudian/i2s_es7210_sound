#include "noise_calibration.h"
#include <math.h>
#include <string.h>

bool noise_cal_profile_valid(const noise_cal_profile_t *profile)
{
    if (!profile) return false;
    for (unsigned ch = 0; ch < 4; ++ch) {
        if (!isfinite(profile->band_rms[ch]) || profile->band_rms[ch] <= 1e-7f ||
            profile->band_rms[ch] > NOISE_CAL_MAX_RMS) return false;
        float sum = 0;
        for (unsigned k = 0; k < GCC_NOISE_BINS; ++k) {
            float p = profile->power[ch][k];
            if (!isfinite(p) || p < 0 || p > 1e6f) return false;
            sum += p;
        }
        if (sum <= 1e-10f || !isfinite(sum)) return false;
    }
    return true;
}

void noise_cal_begin(noise_cal_collector_t *cal, uint32_t now_ms)
{
    memset(cal, 0, sizeof(*cal));
    cal->stage = NOISE_CAL_PREPARING;
    cal->started_ms = now_ms;
}

void noise_cal_feed(noise_cal_collector_t *cal, uint32_t now_ms,
                     const float rms[4], bool clipped,
                     noise_cal_power_reader_t read_power, void *ctx)
{
    if (cal->stage == NOISE_CAL_PREPARING) {
        if ((uint32_t)(now_ms - cal->started_ms) < NOISE_CAL_PREPARE_MS) return;
        cal->stage = NOISE_CAL_MEASURING;
        cal->measuring_ms = now_ms;
    }
    if (cal->stage != NOISE_CAL_MEASURING) return;
    bool usable = !clipped && rms && read_power;
    for (unsigned ch = 0; usable && ch < 4; ++ch) {
        if (!isfinite(rms[ch]) || rms[ch] <= 1e-7f || rms[ch] > NOISE_CAL_MAX_RMS) usable = false;
        else if (cal->accepted >= 10 && rms[ch] >
                 fmaxf(cal->quiet_rms[ch], .00001f) * NOISE_CAL_TRANSIENT_RATIO) usable = false;
    }
    /* Check the full spectrum BEFORE changing the candidate. A malformed
     * frame or one noisy channel must not partially update the other channels. */
    for (unsigned ch = 0; usable && ch < 4; ++ch)
        for (unsigned k = 0; k < GCC_NOISE_BINS; ++k) {
            float p = read_power(ctx, ch, k);
            if (!isfinite(p) || p < 0 || p > 1e6f) { usable = false; break; }
        }
    if (usable) {
        float alpha = 1.0f / (cal->accepted + 1U);
        for (unsigned ch = 0; ch < 4; ++ch) {
            if (!cal->accepted) cal->quiet_rms[ch] = rms[ch];
            else cal->quiet_rms[ch] += (rms[ch] < cal->quiet_rms[ch] ? .05f : .001f) *
                                       (rms[ch] - cal->quiet_rms[ch]);
            cal->profile.band_rms[ch] += alpha * (rms[ch] - cal->profile.band_rms[ch]);
            for (unsigned k = 0; k < GCC_NOISE_BINS; ++k) {
                float p = read_power(ctx, ch, k);
                float *mean = &cal->profile.power[ch][k];
                /* Clip rare spectral spikes after a warm-up, preserving the
                 * nonnegative mean without changing any channel phase. */
                if (cal->accepted >= 20) p = fminf(p, fmaxf(*mean * 8, 1e-12f));
                *mean += alpha * (p - *mean);
            }
        }
        cal->accepted++;
    } else cal->rejected++;
    uint32_t elapsed = now_ms - cal->measuring_ms;
    if (elapsed >= NOISE_CAL_MEASURE_MS && cal->accepted >= NOISE_CAL_MIN_FRAMES &&
        cal->rejected <= cal->accepted / 4U && noise_cal_profile_valid(&cal->profile))
        cal->stage = NOISE_CAL_SAVING;
    else if (elapsed >= NOISE_CAL_TIMEOUT_MS) cal->stage = NOISE_CAL_FAILED;
}

unsigned noise_cal_progress(const noise_cal_collector_t *cal, uint32_t now_ms)
{
    if (cal->stage == NOISE_CAL_SAVING || cal->stage == NOISE_CAL_DONE) return 100;
    if (cal->stage != NOISE_CAL_MEASURING) return 0;
    unsigned time = (unsigned)((uint32_t)(now_ms - cal->measuring_ms) * 100ULL / NOISE_CAL_MEASURE_MS);
    unsigned count = (unsigned)(cal->accepted * 100ULL / NOISE_CAL_MIN_FRAMES);
    unsigned progress = time < count ? time : count;
    return progress < 100 ? progress : 99;
}

bool noise_cal_button_update(noise_cal_button_t *b, bool down, uint32_t now_ms)
{
    if (down != b->raw_down) { b->raw_down = down; b->changed_ms = now_ms; }
    if ((uint32_t)(now_ms - b->changed_ms) < 40U) return false;
    if (!down) { b->armed = true; b->stable_down = b->fired = false; return false; }
    if (!b->armed) return false;
    if (!b->stable_down) { b->stable_down = true; b->pressed_ms = now_ms; }
    if (!b->fired && (uint32_t)(now_ms - b->pressed_ms) >= 3000U) {
        b->fired = true;
        return true;
    }
    return false;
}
