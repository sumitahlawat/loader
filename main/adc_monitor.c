/* Background sweep of all 16 single-ended ADC channels. See adc_monitor.h. */

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "adc_monitor.h"
#include "board_periph.h"

static const char *TAG = "adc_mon";

#if CONFIG_BOARD_PERIPHERALS_ENABLE && CONFIG_BOARD_ADC_MONITOR_ENABLE

#define MONITOR_TASK_STACK      4096
#define MONITOR_TASK_PRIO       3
#define CHANNELS_PER_ADC        8
#define PERIOD_MS               CONFIG_BOARD_ADC_MONITOR_PERIOD_MS

static float             s_volts[ADC_MONITOR_CHANNELS];
static bool              s_valid[ADC_MONITOR_CHANNELS];
static uint32_t          s_sweeps;
static SemaphoreHandle_t s_lock;
static TaskHandle_t      s_task;
static volatile bool     s_stop;

bool adc_monitor_get_volts(float volts[ADC_MONITOR_CHANNELS],
                           bool valid[ADC_MONITOR_CHANNELS])
{
    if (s_lock == NULL || volts == NULL) {
        return false;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    const bool have_data = (s_sweeps > 0);
    if (have_data) {
        memcpy(volts, s_volts, sizeof(s_volts));
        if (valid != NULL) {
            memcpy(valid, s_valid, sizeof(s_valid));
        }
    }
    xSemaphoreGive(s_lock);
    return have_data;
}

uint32_t adc_monitor_sweep_count(void)
{
    return s_sweeps;
}

#if CONFIG_BOARD_ADC_MONITOR_LOG
/*
 * One line per ADC, built with snprintf rather than an eight-argument
 * ESP_LOGI so a missing channel can print as "----------" instead of a
 * plausible-looking zero.
 *
 * Note this relies on %f working in the C library: sdkconfig.defaults sets
 * CONFIG_LIBC_NEWLIB_NANO_FORMAT=n for exactly that reason. With nano
 * formatting enabled these lines would silently come out as "f".
 */
static void log_sweep(const float *volts, const bool *valid)
{
    for (int adc = 0; adc < BOARD_ADC_COUNT; adc++) {
        char line[8 * 12 + 1];
        int  pos = 0;

        for (int ch = 0; ch < CHANNELS_PER_ADC; ch++) {
            const int idx = adc * CHANNELS_PER_ADC + ch;
            const int n = valid[idx]
                ? snprintf(line + pos, sizeof(line) - pos, " %+9.6f", volts[idx])
                : snprintf(line + pos, sizeof(line) - pos, " %9s", "----");
            if (n < 0 || (size_t)n >= sizeof(line) - pos) {
                break;
            }
            pos += n;
        }
        ESP_LOGI(TAG, "ADC%d V:%s", adc, line);
    }
}
#endif /* CONFIG_BOARD_ADC_MONITOR_LOG */

static void monitor_task(void *arg)
{
    (void)arg;

    float volts[ADC_MONITOR_CHANNELS];
    bool  valid[ADC_MONITOR_CHANNELS];

    TickType_t next_wake = xTaskGetTickCount();

    while (!s_stop) {
        const int64_t started = esp_timer_get_time();

        for (int adc = 0; adc < BOARD_ADC_COUNT; adc++) {
            ads1256_handle_t h = board_adc(adc);

            for (int ch = 0; ch < CHANNELS_PER_ADC; ch++) {
                const int idx = adc * CHANNELS_PER_ADC + ch;
                volts[idx] = 0.0f;
                valid[idx] = false;

                if (h == NULL) {
                    continue;
                }

                int32_t raw = 0;
                esp_err_t err = ads1256_read_single_ended(h, (ads1256_ain_t)ch, &raw);
                if (err == ESP_OK) {
                    volts[idx] = ads1256_raw_to_volts(h, raw);
                    valid[idx] = true;
                } else {
                    /* Log once per sweep per ADC rather than per channel: a
                     * dead device would otherwise produce eight identical
                     * lines every period. */
                    if (ch == 0) {
                        ESP_LOGW(TAG, "ADC%d read failed: %s", adc, esp_err_to_name(err));
                    }
                }
            }
        }

        const int64_t sweep_us = esp_timer_get_time() - started;

        xSemaphoreTake(s_lock, portMAX_DELAY);
        memcpy(s_volts, volts, sizeof(s_volts));
        memcpy(s_valid, valid, sizeof(s_valid));
        s_sweeps++;
        xSemaphoreGive(s_lock);

#if CONFIG_BOARD_ADC_MONITOR_LOG
        log_sweep(volts, valid);
#endif

        /*
         * A sweep costs about two conversion periods per channel, so at slow
         * data rates it can outrun the requested period -- 2.5 SPS would need
         * 13 s for 16 channels. Say so instead of quietly free-running, and
         * resync the cadence so the task does not then fire 16 times back to
         * back trying to catch up.
         */
        if (sweep_us / 1000 >= PERIOD_MS) {
            ESP_LOGW(TAG, "sweep took %" PRId64 " ms, longer than the %d ms period"
                          " -- raise the data rate or the period",
                     sweep_us / 1000, PERIOD_MS);
            next_wake = xTaskGetTickCount();
            vTaskDelay(1);
        } else {
            vTaskDelayUntil(&next_wake, pdMS_TO_TICKS(PERIOD_MS));
        }
    }

    s_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t adc_monitor_start(void)
{
    if (s_task != NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
        if (s_lock == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    s_stop = false;
    if (xTaskCreate(monitor_task, "adc_mon", MONITOR_TASK_STACK, NULL,
                    MONITOR_TASK_PRIO, &s_task) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "sweeping %d channels every %d ms",
             ADC_MONITOR_CHANNELS, PERIOD_MS);
    return ESP_OK;
}

void adc_monitor_stop(void)
{
    s_stop = true;
}

#else  /* monitor disabled */

esp_err_t adc_monitor_start(void)
{
    ESP_LOGI(TAG, "ADC monitor disabled in menuconfig");
    return ESP_OK;
}

void adc_monitor_stop(void) { }

bool adc_monitor_get_volts(float volts[ADC_MONITOR_CHANNELS],
                           bool valid[ADC_MONITOR_CHANNELS])
{
    (void)volts; (void)valid;
    return false;
}

uint32_t adc_monitor_sweep_count(void) { return 0; }

#endif
