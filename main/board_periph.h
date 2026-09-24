/*
 * Board wiring: turns the Kconfig pin map into live driver handles.
 *
 * The drivers themselves (ads1256.h, mcp23017.h) take plain config structs and
 * know nothing about Kconfig, so a second board or a runtime-detected variant
 * can bypass this file entirely and call ads1256_add() / mcp23017_add() with
 * its own numbers.
 */
#pragma once

#include "ads1256.h"
#include "esp_err.h"
#include "mcp23017.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BOARD_ADC_COUNT     2

/*
 * Brings up the SPI and I2C buses and every peripheral on them.
 *
 * Returns the first failure, but keeps going past a peripheral that did not
 * answer: a missing ADC should not stop the I/O expander from working, and the
 * BLE stack must come up either way so the board stays field-updatable. Check
 * board_adc()/board_ioexp() for NULL before use.
 */
esp_err_t board_peripherals_init(void);

/* NULL if that device failed to initialise or the board layer is disabled. */
ads1256_handle_t  board_adc(int index);
mcp23017_handle_t board_ioexp(void);

/* Underlying buses, for adding further devices of your own. */
spi_host_device_t       board_spi_host(void);
i2c_master_bus_handle_t board_i2c_bus(void);

/* Reads every single-ended channel of one ADC into volts[8]. Convenience for
 * bring-up; a real acquisition loop will want ads1256_read_channel() directly. */
esp_err_t board_adc_read_all_single_ended(int index, float volts[8]);

#ifdef __cplusplus
}
#endif
