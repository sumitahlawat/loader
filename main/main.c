/*
 * BLE OTA for ESP32 / ESP-IDF v6.1
 *
 * Advertises Espressif's OTA GATT service (0x8018) so the stock "ESP BLE OTA"
 * phone app can scan for the device and push a new application image, plus a
 * custom application service and the on-board ADS1256 / MCP23017 drivers.
 */

#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#include "adc_monitor.h"
#include "ads1256.h"
#include "ble_ota.h"
#include "board_periph.h"
#include "custom_svc.h"

static const char *TAG = "main";

/*
 * Direct ADS1256 hardware probe -- bypasses the board abstraction so you can
 * confirm SPI communication before worrying about the rest of the stack.
 *
 * Reads the DRATE register back (written during reset/init) and one
 * single-ended channel. Call from app_main() before board_peripherals_init()
 * when debugging; remove or gate with #if 0 once the hardware is verified.
 *
 * Wiring assumed: SPI3 (VSPI), SCLK=18, MISO=19, MOSI=23, CS=5, DRDY=25.
 * Change the defines below to match your actual pins.
 */
#define PROBE_SPI_HOST      SPI3_HOST
#define PROBE_PIN_SCLK      18
#define PROBE_PIN_MISO      19
#define PROBE_PIN_MOSI      23
#define PROBE_PIN_CS         5
#define PROBE_PIN_DRDY      25
#define PROBE_PIN_PDWN      22

static void test_adc_direct(void)
{
    ESP_LOGI(TAG, "--- direct ADS1256 probe ---");

    esp_err_t err = ads1256_bus_init(PROBE_SPI_HOST,
                                     PROBE_PIN_MOSI, PROBE_PIN_MISO, PROBE_PIN_SCLK);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI bus init failed: %s", esp_err_to_name(err));
        return;
    }

    ads1256_config_t cfg = ADS1256_CONFIG_DEFAULT();
    cfg.host      = PROBE_SPI_HOST;
    cfg.cs_gpio   = PROBE_PIN_CS;
    cfg.drdy_gpio = PROBE_PIN_DRDY;
    cfg.pdwn_gpio = PROBE_PIN_PDWN;
    cfg.rate      = ADS1256_RATE_1000SPS;
    cfg.pga       = ADS1256_PGA_1;

    ads1256_handle_t adc = NULL;
    err = ads1256_add(&cfg, &adc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ads1256_add failed: %s", esp_err_to_name(err));
        ads1256_bus_free(PROBE_SPI_HOST);
        return;
    }

    /* Read DRATE back as a comms sanity check. */
    uint8_t drate = 0;
    if (ads1256_read_reg(adc, ADS1256_REG_DRATE, &drate) == ESP_OK) {
        ESP_LOGI(TAG, "DRATE = 0x%02x (wrote 0x%02x) -- %s",
                 drate, (uint8_t)ADS1256_RATE_1000SPS,
                 drate == (uint8_t)ADS1256_RATE_1000SPS ? "OK" : "MISMATCH");
    }

    /* Read all 8 single-ended channels once. */
    for (int ch = 0; ch < 8; ch++) {
        int32_t raw = 0;
        err = ads1256_read_single_ended(adc, (ads1256_ain_t)ch, &raw);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "AIN%d = %ld  (%+.6f V)", ch, (long)raw,
                     ads1256_raw_to_volts(adc, raw));
        } else {
            ESP_LOGW(TAG, "AIN%d read failed: %s", ch, esp_err_to_name(err));
        }
    }

    ads1256_remove(adc);
    ads1256_bus_free(PROBE_SPI_HOST);
    ESP_LOGI(TAG, "--- probe done ---");
}

static void log_boot_info(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_app_desc_t *desc = esp_app_get_description();

    ESP_LOGI(TAG, "running from '%s' @ 0x%08" PRIx32,
             running->label, (uint32_t)running->address);
    ESP_LOGI(TAG, "app version '%s', built %s %s",
             desc->version, desc->date, desc->time);
}

/*
 * With CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE the freshly flashed image boots in
 * PENDING_VERIFY and the bootloader reverts to the previous app on the next
 * reset unless we confirm it. Confirming immediately is fine for a demo; in a
 * real product, hold off until the app has proven itself (radio up, sensors
 * responding, cloud reachable, whatever "working" means for you).
 */
static void confirm_image_if_pending(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;

    if (esp_ota_get_state_partition(running, &state) != ESP_OK) {
        return;
    }
    if (state == ESP_OTA_IMG_PENDING_VERIFY) {
        ESP_LOGW(TAG, "image is PENDING_VERIFY -- marking it valid");
        esp_ota_mark_app_valid_cancel_rollback();
    }
}

/* The ADCs are covered by the monitor task; just prove the expander at boot. */
static void log_ioexp_snapshot(void)
{
    mcp23017_handle_t io = board_ioexp();
    if (io == NULL) {
        return;
    }
    uint16_t pins = 0;
    if (mcp23017_read_all(io, &pins) == ESP_OK) {
        ESP_LOGI(TAG, "MCP23017: A=0x%02x B=0x%02x", pins & 0xFF, (pins >> 8) & 0xFF);
    }
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    log_boot_info();
    confirm_image_if_pending();

    /* Direct ADS1256 hardware probe.  Remove (or gate with #if 0) once the
     * SPI link is confirmed working on the target board. */
    test_adc_direct();

    /* Deliberately not ESP_ERROR_CHECK: a peripheral that is absent or
     * miswired must not take down the BLE stack, because OTA is how the board
     * gets fixed. Errors are logged by the board layer. */
    board_peripherals_init();
    log_ioexp_snapshot();
    adc_monitor_start();

    ESP_ERROR_CHECK(ble_ota_proto_start());
    ESP_ERROR_CHECK(ble_ota_gatts_start());

    ESP_LOGI(TAG, "ready -- open the ESP BLE OTA app and connect to \"%s\"",
             CONFIG_BLE_OTA_DEVICE_NAME);
}
