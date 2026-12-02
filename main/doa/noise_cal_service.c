#include "noise_cal_service.h"
#include "noise_calibration.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define NOISE_CAL_BOOT_GPIO GPIO_NUM_0
#define NOISE_CAL_RECORD_MAGIC 0x4e43414cU
#define NOISE_CAL_RECORD_VERSION 1U
typedef struct {
    uint32_t magic, version;
    noise_cal_capture_t capture;
    /* ~2KB compact logarithmic PSD fits the existing 24KB NVS partition,
     * including old+new records during atomic replacement. Error <=0.36dB.
     * 0 means zero; 1..255 map -120..60dB FFT power. */
    uint8_t log_power[4][GCC_NOISE_BINS];
    float band_rms[4];
    uint32_t checksum;
} calibration_record_t;

static const char *TAG = "noise_cal";
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static noise_cal_collector_t *s_collector;
static noise_cal_capture_t s_capture;
static bool s_available, s_storage, s_saved, s_request, s_cancel, s_busy;
static bool s_load_pending, s_save_job;
static int s_save_result;
static noise_cal_stage_t s_stage;
static unsigned s_progress, s_accepted, s_rejected;
static float s_saved_rms[4];
static const char *s_error = "none";

static uint32_t checksum(const calibration_record_t *record)
{
    const unsigned char *p = (const unsigned char *)record;
    uint32_t hash = 2166136261U;
    for (size_t i = 0; i < offsetof(calibration_record_t, checksum); ++i)
        hash = (hash ^ p[i]) * 16777619U;
    return hash;
}

static bool record_valid(const calibration_record_t *r)
{
    return r->magic == NOISE_CAL_RECORD_MAGIC && r->version == NOISE_CAL_RECORD_VERSION &&
           memcmp(&r->capture, &s_capture, sizeof(s_capture)) == 0 &&
           r->checksum == checksum(r);
}

static void decode(const calibration_record_t *r, noise_cal_profile_t *profile)
{
    memcpy(profile->band_rms, r->band_rms, sizeof(r->band_rms));
    for (unsigned ch = 0; ch < 4; ++ch)
        for (unsigned k = 0; k < GCC_NOISE_BINS; ++k) {
            unsigned code = r->log_power[ch][k];
            profile->power[ch][k] = code ? powf(10.f, (-120.f + (code - 1) * (180.f / 254.f)) / 10.f) : 0;
        }
}

static bool store_candidate(void)
{
    if (!s_storage) return false;
    calibration_record_t *r = calloc(1, sizeof(*r));
    if (!r) return false;
    r->magic = NOISE_CAL_RECORD_MAGIC;
    r->version = NOISE_CAL_RECORD_VERSION;
    r->capture = s_capture;
    memcpy(r->band_rms, s_collector->profile.band_rms, sizeof(r->band_rms));
    for (unsigned ch = 0; ch < 4; ++ch)
        for (unsigned k = 0; k < GCC_NOISE_BINS; ++k) {
            float p = s_collector->profile.power[ch][k];
            float code = p > 0 ? 1.f + (10.f * log10f(p) + 120.f) * (254.f / 180.f) : 0;
            r->log_power[ch][k] = p > 0 ? (uint8_t)lrintf(fmaxf(1, fminf(255, code))) : 0;
        }
    r->checksum = checksum(r);
    nvs_handle_t nvs;
    esp_err_t err = nvs_open("noise_cal", NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_blob(nvs, "profile", r, sizeof(*r));
        if (err == ESP_OK) err = nvs_commit(nvs);
        nvs_close(nvs);
    }
    free(r);
    return err == ESP_OK;
}

static void publish(uint32_t now_ms)
{
    portENTER_CRITICAL(&s_lock);
    s_stage = s_request ? NOISE_CAL_PREPARING : s_collector->stage;
    s_progress = s_request ? 0 : noise_cal_progress(s_collector, now_ms);
    s_accepted = s_request ? 0 : s_collector->accepted;
    s_rejected = s_request ? 0 : s_collector->rejected;
    s_busy = s_stage == NOISE_CAL_PREPARING || s_stage == NOISE_CAL_MEASURING || s_stage == NOISE_CAL_SAVING;
    portEXIT_CRITICAL(&s_lock);
}

bool noise_cal_service_request(bool cancel)
{
    portENTER_CRITICAL(&s_lock);
    bool allowed = s_available && (cancel ? s_busy && s_stage != NOISE_CAL_SAVING : !s_busy);
    if (allowed) {
        if (cancel) s_cancel = true;
        else {
            s_request = true; s_busy = true; s_stage = NOISE_CAL_PREPARING; s_error = "none";
            s_progress = s_accepted = s_rejected = 0;
        }
    }
    portEXIT_CRITICAL(&s_lock);
    return allowed;
}

void noise_cal_service_json(char *out, size_t size)
{
    static const char *stages[] = {"idle", "preparing", "measuring", "saving", "done", "failed", "cancelled"};
    portENTER_CRITICAL(&s_lock);
    bool available = s_available, saved = s_saved, storage = s_storage;
    unsigned stage = s_stage, progress = s_progress, accepted = s_accepted, rejected = s_rejected;
    const char *error = s_error;
    float floor = fmaxf(fmaxf(s_saved_rms[0], s_saved_rms[1]), fmaxf(s_saved_rms[2], s_saved_rms[3]));
    portEXIT_CRITICAL(&s_lock);
    snprintf(out, size, "{\"available\":%s,\"saved\":%s,\"storage\":%s,\"state\":\"%s\","
             "\"progress\":%u,\"accepted\":%u,\"rejected\":%u,\"error\":\"%s\",\"quiet_rms\":%.7f}",
             available ? "true" : "false", saved ? "true" : "false", storage ? "true" : "false",
             stages[stage], progress, accepted, rejected, error, (double)floor);
}

static void worker(void *arg)
{
    (void)arg;
    noise_cal_button_t button = {0};
    for (;;) {
        if (noise_cal_button_update(&button, gpio_get_level(NOISE_CAL_BOOT_GPIO) == 0,
                                     (uint32_t)(esp_timer_get_time() / 1000)))
            noise_cal_service_request(false);
        portENTER_CRITICAL(&s_lock);
        bool job = s_save_job;
        s_save_job = false;
        portEXIT_CRITICAL(&s_lock);
        if (job) {
            bool ok = store_candidate();
            portENTER_CRITICAL(&s_lock);
            s_save_result = ok ? 1 : -1;
            portEXIT_CRITICAL(&s_lock);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

bool noise_cal_service_init(const noise_cal_capture_t *capture, bool audio_available)
{
    s_capture = *capture;
    s_collector = calloc(1, sizeof(*s_collector));
    if (!s_collector || !audio_available) { free(s_collector); s_collector = NULL; return false; }
    /* Do not erase NVS on errors: preserve other settings and old calibration. */
    s_storage = nvs_flash_init() == ESP_OK;
    if (s_storage) {
        calibration_record_t *r = malloc(sizeof(*r));
        nvs_handle_t nvs;
        if (r && nvs_open("noise_cal", NVS_READONLY, &nvs) == ESP_OK) {
            size_t size = sizeof(*r);
            if (nvs_get_blob(nvs, "profile", r, &size) == ESP_OK && size == sizeof(*r) && record_valid(r)) {
                decode(r, &s_collector->profile);
                if (noise_cal_profile_valid(&s_collector->profile)) {
                    s_load_pending = s_saved = true;
                    memcpy(s_saved_rms, s_collector->profile.band_rms, sizeof(s_saved_rms));
                    ESP_LOGI(TAG, "Loaded saved four-microphone noise profile");
                }
            }
            nvs_close(nvs);
        }
        free(r);
    }
    gpio_config_t gpio = {.pin_bit_mask = 1ULL << NOISE_CAL_BOOT_GPIO,
                          .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE};
    if (gpio_config(&gpio) != ESP_OK ||
        xTaskCreatePinnedToCore(worker, "noise_cal", 4096, NULL, 2, NULL, 0) != pdPASS) {
        free(s_collector); s_collector = NULL; return false;
    }
    portENTER_CRITICAL(&s_lock);
    s_available = true;
    portEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "Hold BOOT GPIO0 for 3s after startup, or use web noise calibration");
    return true;
}

bool noise_cal_service_poll(uint32_t now_ms)
{
    if (!s_collector) return false;
    if (s_load_pending) {
        gcc_phat_apply_noise_profile(s_collector->profile.power, s_capture.sample_rate, s_capture.frame_len);
        s_load_pending = false;
    }
    portENTER_CRITICAL(&s_lock);
    bool start = s_request, cancel = s_cancel;
    int result = s_save_result;
    s_request = s_cancel = false;
    s_save_result = 0;
    portEXIT_CRITICAL(&s_lock);
    if (start) { noise_cal_begin(s_collector, now_ms); ESP_LOGI(TAG, "Prepare: keep quiet, release BOOT"); }
    if (cancel && s_collector->stage != NOISE_CAL_SAVING) s_collector->stage = NOISE_CAL_CANCELLED;
    if (result) {
        if (result > 0) {
            gcc_phat_apply_noise_profile(s_collector->profile.power, s_capture.sample_rate, s_capture.frame_len);
            s_collector->stage = NOISE_CAL_DONE;
            portENTER_CRITICAL(&s_lock);
            s_saved = true;
            memcpy(s_saved_rms, s_collector->profile.band_rms, sizeof(s_saved_rms));
            portEXIT_CRITICAL(&s_lock);
            ESP_LOGI(TAG, "Noise calibration saved and applied (%u frames)", s_collector->accepted);
        } else {
            s_collector->stage = NOISE_CAL_FAILED;
            portENTER_CRITICAL(&s_lock); s_error = "save_failed"; portEXIT_CRITICAL(&s_lock);
            ESP_LOGE(TAG, "Save failed; previous noise profile retained");
        }
    }
    publish(now_ms);
    return s_collector->stage == NOISE_CAL_PREPARING || s_collector->stage == NOISE_CAL_MEASURING ||
           s_collector->stage == NOISE_CAL_SAVING;
}

static float read_power(void *ctx, unsigned ch, unsigned k)
{
    (void)ctx;
    return gcc_phat_frame_power(ch, k);
}

void noise_cal_service_feed(uint32_t now_ms, const float rms[4], bool clipped)
{
    if (!s_collector) return;
    noise_cal_stage_t before = s_collector->stage;
    noise_cal_feed(s_collector, now_ms, rms, clipped, read_power, NULL);
    if (before != NOISE_CAL_SAVING && s_collector->stage == NOISE_CAL_SAVING) {
        portENTER_CRITICAL(&s_lock); s_save_job = true; portEXIT_CRITICAL(&s_lock);
    }
    if (before != NOISE_CAL_FAILED && s_collector->stage == NOISE_CAL_FAILED) {
        portENTER_CRITICAL(&s_lock); s_error = "not_quiet"; portEXIT_CRITICAL(&s_lock);
        ESP_LOGW(TAG, "Calibration rejected; keep room quiet and check all four microphones");
    }
    publish(now_ms);
}
