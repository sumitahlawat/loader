/* Board wiring for the ADS1256 pair and the MCP23017. See board_periph.h. */

#include <stddef.h>

#include "esp_log.h"
#include "sdkconfig.h"

#include "board_periph.h"

static const char *TAG = "board";

#if CONFIG_BOARD_PERIPHERALS_ENABLE

#ifdef CONFIG_BOARD_ADS1256_SPI2
#define BOARD_SPI_HOST      SPI2_HOST
#else
#define BOARD_SPI_HOST      SPI3_HOST
#endif

/* Kconfig bools vanish entirely when set to n, so fold them into real values. */
#ifdef CONFIG_BOARD_ADS1256_BUFFER_EN
#define BOARD_ADS1256_BUFFER    true
#else
#define BOARD_ADS1256_BUFFER    false
#endif

#ifdef CONFIG_BOARD_MCP23017_INTERNAL_PULLUP
#define BOARD_I2C_PULLUP        true
#else
#define BOARD_I2C_PULLUP        false
#endif

static ads1256_handle_t        s_adc[BOARD_ADC_COUNT];
static mcp23017_handle_t       s_ioexp;
static i2c_master_bus_handle_t s_i2c_bus;

static ads1256_config_t adc_config(int cs, int drdy, int reset, int pdwn)
{
    ads1256_config_t cfg = ADS1256_CONFIG_DEFAULT();
    cfg.host       = BOARD_SPI_HOST;
    cfg.cs_gpio    = (gpio_num_t)cs;
    cfg.drdy_gpio  = (gpio_num_t)drdy;
    cfg.reset_gpio = (reset < 0) ? GPIO_NUM_NC : (gpio_num_t)reset;
    cfg.pdwn_gpio  = (pdwn  < 0) ? GPIO_NUM_NC : (gpio_num_t)pdwn;
    cfg.sclk_hz    = CONFIG_BOARD_ADS1256_SCLK_HZ;
    cfg.fclkin_hz  = CONFIG_BOARD_ADS1256_FCLKIN_HZ;
    cfg.vref       = (float)CONFIG_BOARD_ADS1256_VREF_MV / 1000.0f;
    cfg.pga        = (ads1256_pga_t)CONFIG_BOARD_ADS1256_PGA;
    cfg.rate       = (ads1256_rate_t)CONFIG_BOARD_ADS1256_RATE_CODE;
    cfg.buffer_en  = BOARD_ADS1256_BUFFER;
    cfg.auto_cal   = true;
    return cfg;
}

static esp_err_t init_adcs(void)
{
    esp_err_t err = ads1256_bus_init(BOARD_SPI_HOST,
                                     (gpio_num_t)CONFIG_BOARD_ADS1256_PIN_MOSI,
                                     (gpio_num_t)CONFIG_BOARD_ADS1256_PIN_MISO,
                                     (gpio_num_t)CONFIG_BOARD_ADS1256_PIN_SCLK);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI bus init failed: %s", esp_err_to_name(err));
        return err;
    }

    const ads1256_config_t cfgs[BOARD_ADC_COUNT] = {
        adc_config(CONFIG_BOARD_ADS1256_A_PIN_CS,
                   CONFIG_BOARD_ADS1256_A_PIN_DRDY,
                   CONFIG_BOARD_ADS1256_A_PIN_RESET,
                   CONFIG_BOARD_ADS1256_A_PIN_PDWN),
        adc_config(CONFIG_BOARD_ADS1256_B_PIN_CS,
                   CONFIG_BOARD_ADS1256_B_PIN_DRDY,
                   CONFIG_BOARD_ADS1256_B_PIN_RESET,
                   CONFIG_BOARD_ADS1256_B_PIN_PDWN),
    };

    esp_err_t first_error = ESP_OK;
    for (int i = 0; i < BOARD_ADC_COUNT; i++) {
        esp_err_t e = ads1256_add(&cfgs[i], &s_adc[i]);
        if (e != ESP_OK) {
            ESP_LOGE(TAG, "ADS1256 %d init failed: %s", i, esp_err_to_name(e));
            s_adc[i] = NULL;
            if (first_error == ESP_OK) {
                first_error = e;
            }
        }
    }
    return first_error;
}

static esp_err_t init_ioexp(void)
{
    const i2c_master_bus_config_t buscfg = {
        .i2c_port          = CONFIG_BOARD_MCP23017_I2C_PORT,
        .sda_io_num        = (gpio_num_t)CONFIG_BOARD_MCP23017_PIN_SDA,
        .scl_io_num        = (gpio_num_t)CONFIG_BOARD_MCP23017_PIN_SCL,
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags = {
            .enable_internal_pullup = BOARD_I2C_PULLUP,
        },
    };

    esp_err_t err = i2c_new_master_bus(&buscfg, &s_i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus init failed: %s", esp_err_to_name(err));
        return err;
    }

    mcp23017_config_t cfg = MCP23017_CONFIG_DEFAULT();
    cfg.bus          = s_i2c_bus;
    cfg.address      = CONFIG_BOARD_MCP23017_ADDRESS;
    cfg.scl_speed_hz = CONFIG_BOARD_MCP23017_SCL_HZ;

    err = mcp23017_add(&cfg, &s_ioexp);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MCP23017 init failed: %s", esp_err_to_name(err));
        s_ioexp = NULL;
    }
    return err;
}

esp_err_t board_peripherals_init(void)
{
    const esp_err_t adc_err = init_adcs();
    const esp_err_t io_err  = init_ioexp();
    return (adc_err != ESP_OK) ? adc_err : io_err;
}

ads1256_handle_t board_adc(int index)
{
    if (index < 0 || index >= BOARD_ADC_COUNT) {
        return NULL;
    }
    return s_adc[index];
}

mcp23017_handle_t board_ioexp(void)             { return s_ioexp; }
spi_host_device_t board_spi_host(void)          { return BOARD_SPI_HOST; }
i2c_master_bus_handle_t board_i2c_bus(void)     { return s_i2c_bus; }

esp_err_t board_adc_read_all_single_ended(int index, float volts[8])
{
    ads1256_handle_t adc = board_adc(index);
    if (adc == NULL || volts == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    for (int ch = 0; ch < 8; ch++) {
        int32_t raw = 0;
        esp_err_t err = ads1256_read_single_ended(adc, (ads1256_ain_t)ch, &raw);
        if (err != ESP_OK) {
            return err;
        }
        volts[ch] = ads1256_raw_to_volts(adc, raw);
    }
    return ESP_OK;
}

#else  /* !CONFIG_BOARD_PERIPHERALS_ENABLE */

esp_err_t board_peripherals_init(void)
{
    ESP_LOGI(TAG, "board peripherals disabled in menuconfig");
    return ESP_OK;
}

ads1256_handle_t board_adc(int index)           { (void)index; return NULL; }
mcp23017_handle_t board_ioexp(void)             { return NULL; }
spi_host_device_t board_spi_host(void)          { return SPI3_HOST; }
i2c_master_bus_handle_t board_i2c_bus(void)     { return NULL; }

esp_err_t board_adc_read_all_single_ended(int index, float volts[8])
{
    (void)index; (void)volts;
    return ESP_ERR_INVALID_STATE;
}

#endif /* CONFIG_BOARD_PERIPHERALS_ENABLE */
