/*
 * Background sweep of all 16 single-ended ADC channels.
 *
 * Channel index maps to hardware as:
 *   0..7   -> ADC 0, AIN0..AIN7 (each against AINCOM)
 *   8..15  -> ADC 1, AIN0..AIN7
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ADC_MONITOR_CHANNELS    16

/* Start the sweep task. Safe to call when no ADC came up -- those channels
 * simply stay invalid. */
esp_err_t adc_monitor_start(void);
void      adc_monitor_stop(void);

/*
 * Copy the most recent sweep. `valid` (may be NULL) marks per channel whether
 * the reading is real; a channel whose ADC is missing or whose last read failed
 * is reported invalid rather than as a plausible-looking 0.0 V.
 *
 * Returns false if no sweep has completed yet.
 */
bool adc_monitor_get_volts(float volts[ADC_MONITOR_CHANNELS],
                           bool valid[ADC_MONITOR_CHANNELS]);

/* Monotonic count of completed sweeps -- lets a caller tell fresh data from
 * stale without timestamping. */
uint32_t adc_monitor_sweep_count(void);

#ifdef __cplusplus
}
#endif
