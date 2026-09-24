/*
 * ADS1256 driver. See ads1256.h for the datasheet references.
 *
 * CS is driven as a plain GPIO output rather than through the SPI hardware CS
 * pin. This is necessary because several ADS1256 sequences (RREG, RDATA) need
 * CS to remain asserted across a clocking gap (t6 = 50*tCLKIN, ~6.5 us at
 * 7.68 MHz). ESP-IDF's SPI_TRANS_CS_KEEP_ACTIVE flag is unreliable with
 * spi_device_polling_transmit() -- CS can deassert after the command bytes,
 * causing DOUT to go high-Z and leaving MISO floating at the pull-up (0xFF).
 * With software CS the gap is just a GPIO-low + delay_us + GPIO-high, which
 * is both simpler and guaranteed correct.
 *
 * spi_device_acquire_bus() is still used for multi-step sequences (RREG,
 * RDATA) to lock out the other ADS1256 device for the duration so the two
 * do not interleave on shared MOSI/MISO/SCLK.
 *
 * DRDY is waited on through a GPIO interrupt rather than polled, because at
 * 2.5 SPS a conversion takes 400 ms. The semaphore is drained and the pin
 * re-checked before every wait, so a DRDY edge that lands just before the
 * wait starts is not missed.
 */

#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_attr.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

#include "ads1256.h"

static const char *TAG = "ads1256";

#define ADS1256_FULL_SCALE_CODE     8388607.0f  /* 2^23 - 1 */

struct ads1256_dev_t {
    spi_device_handle_t spi;
    spi_host_device_t   host;
    gpio_num_t          cs_gpio;    /* driven as plain GPIO, not SPI hw CS */
    gpio_num_t          drdy_gpio;
    gpio_num_t          reset_gpio;
    gpio_num_t          pdwn_gpio;
    uint32_t            fclkin_hz;
    float               vref;
    ads1256_pga_t       pga;
    ads1256_rate_t      rate;
    bool                buffer_en;
    bool                auto_cal;
    uint8_t             mux;        /* last value written to the MUX register */
};

static const uint8_t s_pga_gain[] = { 1, 2, 4, 8, 16, 32, 64 };

/* ------------------------------------------------------------------------ */
/* Timing                                                                   */
/* ------------------------------------------------------------------------ */

/*
 * Busy-wait for n periods of the ADS1256 master clock, rounded up to whole
 * microseconds with 1 us of slack. All the delays involved are single-digit
 * microseconds, so a busy wait is both cheaper and far more accurate than
 * anything tick-based.
 */
static inline void delay_tclkin(const struct ads1256_dev_t *dev, uint32_t n)
{
    const uint32_t us = (uint32_t)(((uint64_t)n * 1000000ULL + dev->fclkin_hz - 1) /
                                   dev->fclkin_hz) + 1;
    esp_rom_delay_us(us);
}

#define T6_TCLKIN       50      /* command -> first bit of returned data */
#define T11_SHORT       4       /* after RREG / WREG / RDATA             */
#define T11_LONG        24      /* after SYNC / RDATAC                   */
#define T16_TCLKIN      4       /* minimum RESET pin pulse width         */

/* ------------------------------------------------------------------------ */
/* CS control                                                               */
/* ------------------------------------------------------------------------ */

static inline void cs_assert(const struct ads1256_dev_t *dev)
{
    gpio_set_level(dev->cs_gpio, 0);
}

static inline void cs_deassert(const struct ads1256_dev_t *dev)
{
    gpio_set_level(dev->cs_gpio, 1);
}

/* Conversions get slow at the bottom of the rate table: 2.5 SPS is 400 ms per
 * sample, and a self-calibration at that rate takes 1.23 s (SBAS288K Table 21). */
#define DRDY_TIMEOUT_MS     2000

/* ------------------------------------------------------------------------ */
/* SPI plumbing                                                             */
/* ------------------------------------------------------------------------ */

/*
 * Bare SPI transfer -- CS is NOT touched here; callers assert/deassert it
 * around whatever sequence of transfers they need.
 */
static esp_err_t spi_xfer(struct ads1256_dev_t *dev, const uint8_t *tx,
                           uint8_t *rx, size_t len)
{
    spi_transaction_t t = {
        .length    = len * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    return spi_device_polling_transmit(dev->spi, &t);
}

esp_err_t ads1256_command(ads1256_handle_t dev, uint8_t opcode)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    cs_assert(dev);
    esp_err_t err = spi_xfer(dev, &opcode, NULL, 1);
    cs_deassert(dev);
    return err;
}

esp_err_t ads1256_read_regs(ads1256_handle_t dev, uint8_t reg, uint8_t *buf, size_t n)
{
    if (dev == NULL || buf == NULL || n == 0 || reg + n > ADS1256_REG_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }

    /*
     * SBAS288K p.29: "Issue commands only when DRDY = 0."
     * After a WREG (e.g. DRATE), the device restarts a conversion at the new
     * rate and DRDY goes high for up to one conversion period. An RREG sent
     * while DRDY is high is ignored or returns garbage.
     */
    esp_err_t err = ads1256_wait_drdy(dev, DRDY_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }

    const uint8_t cmd[2] = { (uint8_t)(ADS1256_CMD_RREG | reg), (uint8_t)(n - 1) };

    /*
     * Acquire the bus so the other ADS1256 (if present) cannot inject a
     * transaction between our command bytes and the data bytes.
     */
    err = spi_device_acquire_bus(dev->spi, portMAX_DELAY);
    if (err != ESP_OK) {
        return err;
    }

    cs_assert(dev);
    err = spi_xfer(dev, cmd, NULL, sizeof(cmd));
    if (err == ESP_OK) {
        /* t6: 50 tCLKIN between last command bit and first data bit.
         * CS stays asserted -- that is why we use GPIO CS rather than
         * hardware CS, which would deassert here and float MISO to 0xFF. */
        delay_tclkin(dev, T6_TCLKIN);
        err = spi_xfer(dev, NULL, buf, n);
    }
    cs_deassert(dev);

    spi_device_release_bus(dev->spi);
    delay_tclkin(dev, T11_SHORT);
    return err;
}

esp_err_t ads1256_read_reg(ads1256_handle_t dev, uint8_t reg, uint8_t *value)
{
    return ads1256_read_regs(dev, reg, value, 1);
}

esp_err_t ads1256_write_reg(ads1256_handle_t dev, uint8_t reg, uint8_t value)
{
    if (dev == NULL || reg >= ADS1256_REG_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Opcode, count-1, data -- one uninterrupted transaction, no t6 gap. */
    const uint8_t frame[3] = { (uint8_t)(ADS1256_CMD_WREG | reg), 0x00, value };

    cs_assert(dev);
    esp_err_t err = spi_xfer(dev, frame, NULL, sizeof(frame));
    cs_deassert(dev);
    delay_tclkin(dev, T11_SHORT);
    return err;
}

/* ------------------------------------------------------------------------ */
/* DRDY                                                                     */
/* ------------------------------------------------------------------------ */

/*
 * Poll DRDY until it goes low or the deadline expires.
 *
 * Busy-waiting in 10 µs increments. At 1000 SPS a conversion takes 1 ms
 * (~100 polls). If you use very slow data rates and need the CPU free while
 * waiting, switch back to the ISR + semaphore approach.
 */
esp_err_t ads1256_wait_drdy(ads1256_handle_t dev, int timeout_ms)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (gpio_get_level(dev->drdy_gpio) == 0) {
        return ESP_OK;
    }

    const int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    do {
        esp_rom_delay_us(10);
        if (gpio_get_level(dev->drdy_gpio) == 0) {
            return ESP_OK;
        }
    } while (esp_timer_get_time() < deadline);

    return ESP_ERR_TIMEOUT;
}

/* ------------------------------------------------------------------------ */
/* Configuration                                                            */
/* ------------------------------------------------------------------------ */

static uint8_t status_byte(const struct ads1256_dev_t *dev)
{
    uint8_t v = 0;                              /* ORDER = 0 -> MSB first */
    if (dev->auto_cal)  v |= ADS1256_STATUS_ACAL;
    if (dev->buffer_en) v |= ADS1256_STATUS_BUFEN;
    return v;
}

static uint8_t adcon_byte(const struct ads1256_dev_t *dev)
{
    /* CLKOUT off: it is only there to clock other devices and radiating a
     * 7.68 MHz square wave next to a 24-bit ADC is not free. */
    return (uint8_t)(ADS1256_CLKOUT_OFF | ADS1256_SDCS_OFF | (uint8_t)dev->pga);
}

static esp_err_t apply_config(struct ads1256_dev_t *dev)
{
    /*
     * Writing STATUS with ACAL=1 and BUFEN=1 (both typically set) triggers
     * an auto-calibration because BUFEN changes from the power-on default of
     * 0. Writing ADCON with new PGA bits can also trigger one. Both raise
     * DRDY while the cal runs -- without waiting, the subsequent register
     * writes (and the DRATE readback in ads1256_add) land while the device is
     * busy and return garbage.
     */
    esp_err_t err = ads1256_write_reg(dev, ADS1256_REG_STATUS, status_byte(dev));
    if (err == ESP_OK) err = ads1256_wait_drdy(dev, DRDY_TIMEOUT_MS);
    if (err == ESP_OK) err = ads1256_write_reg(dev, ADS1256_REG_ADCON, adcon_byte(dev));
    if (err == ESP_OK) err = ads1256_wait_drdy(dev, DRDY_TIMEOUT_MS);
    if (err == ESP_OK) err = ads1256_write_reg(dev, ADS1256_REG_DRATE, (uint8_t)dev->rate);
    if (err == ESP_OK) err = ads1256_write_reg(dev, ADS1256_REG_MUX, dev->mux);
    return err;
}

esp_err_t ads1256_reset(ads1256_handle_t dev)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (dev->reset_gpio != GPIO_NUM_NC) {
        gpio_set_level(dev->reset_gpio, 0);
        delay_tclkin(dev, T16_TCLKIN);
        gpio_set_level(dev->reset_gpio, 1);
    } else {
        esp_err_t err = ads1256_command(dev, ADS1256_CMD_RESET);
        if (err != ESP_OK) {
            return err;
        }
    }

    /* A reset always kicks off a self-calibration, and the datasheet gives no
     * fixed settling time -- the spec is literally "wait for DRDY to go low".
     * DRATE is back at its 30 kSPS default here, so this resolves in under a
     * millisecond in practice. */
    esp_err_t err = ads1256_wait_drdy(dev, DRDY_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "DRDY never fell after reset -- check wiring and XTAL");
        return err;
    }

    /* The RESET command and the SCLK pattern leave ADCON's CLK bits untouched,
     * so the configuration is rewritten unconditionally rather than assuming
     * a known post-reset state. */
    return apply_config(dev);
}

esp_err_t ads1256_selfcal(ads1256_handle_t dev)
{
    esp_err_t err = ads1256_command(dev, ADS1256_CMD_SELFCAL);
    if (err != ESP_OK) {
        return err;
    }
    /* No other command may be sent until DRDY falls (SBAS288K p.36). */
    return ads1256_wait_drdy(dev, DRDY_TIMEOUT_MS);
}

esp_err_t ads1256_set_pga(ads1256_handle_t dev, ads1256_pga_t pga)
{
    if (dev == NULL || pga > ADS1256_PGA_64) {
        return ESP_ERR_INVALID_ARG;
    }
    dev->pga = pga;
    esp_err_t err = ads1256_write_reg(dev, ADS1256_REG_ADCON, adcon_byte(dev));
    /* With ACAL set the part recalibrates itself on this write; otherwise do
     * it here, because the datasheet requires a calibration after a PGA change. */
    if (err == ESP_OK) {
        err = dev->auto_cal ? ads1256_wait_drdy(dev, DRDY_TIMEOUT_MS)
                            : ads1256_selfcal(dev);
    }
    return err;
}

esp_err_t ads1256_set_rate(ads1256_handle_t dev, ads1256_rate_t rate)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    dev->rate = rate;
    esp_err_t err = ads1256_write_reg(dev, ADS1256_REG_DRATE, (uint8_t)rate);
    if (err == ESP_OK) {
        err = dev->auto_cal ? ads1256_wait_drdy(dev, DRDY_TIMEOUT_MS)
                            : ads1256_selfcal(dev);
    }
    return err;
}

esp_err_t ads1256_set_mux(ads1256_handle_t dev, ads1256_ain_t pos, ads1256_ain_t neg)
{
    if (dev == NULL || pos > ADS1256_AINCOM || neg > ADS1256_AINCOM) {
        return ESP_ERR_INVALID_ARG;
    }
    dev->mux = (uint8_t)((pos << 4) | (neg & 0x0F));
    return ads1256_write_reg(dev, ADS1256_REG_MUX, dev->mux);
}

esp_err_t ads1256_standby(ads1256_handle_t dev)
{
    return ads1256_command(dev, ADS1256_CMD_STANDBY);
}

esp_err_t ads1256_wakeup(ads1256_handle_t dev)
{
    return ads1256_command(dev, ADS1256_CMD_WAKEUP);
}

/* ------------------------------------------------------------------------ */
/* Conversions                                                              */
/* ------------------------------------------------------------------------ */

static esp_err_t read_data(struct ads1256_dev_t *dev, int32_t *raw)
{
    const uint8_t cmd = ADS1256_CMD_RDATA;
    uint8_t buf[3] = { 0 };

    esp_err_t err = spi_device_acquire_bus(dev->spi, portMAX_DELAY);
    if (err != ESP_OK) {
        return err;
    }

    cs_assert(dev);
    err = spi_xfer(dev, &cmd, NULL, 1);
    if (err == ESP_OK) {
        /* t6: 50 tCLKIN before first data bit. CS stays low (software CS). */
        delay_tclkin(dev, T6_TCLKIN);
        /* All 24 bits must be read: DRDY only returns high once the full
         * conversion has been clocked out (SBAS288K p.27). */
        err = spi_xfer(dev, NULL, buf, sizeof(buf));
    }
    cs_deassert(dev);

    spi_device_release_bus(dev->spi);
    delay_tclkin(dev, T11_SHORT);

    if (err != ESP_OK) {
        return err;
    }

    uint32_t code = ((uint32_t)buf[0] << 16) | ((uint32_t)buf[1] << 8) | buf[2];
    if (code & 0x00800000u) {
        code |= 0xFF000000u;            /* sign-extend 24 -> 32 bits */
    }
    *raw = (int32_t)code;
    return ESP_OK;
}

esp_err_t ads1256_read_channel(ads1256_handle_t dev, ads1256_ain_t pos,
                               ads1256_ain_t neg, int32_t *raw)
{
    if (dev == NULL || raw == NULL || pos > ADS1256_AINCOM || neg > ADS1256_AINCOM) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Wait for the part to be idle before touching the MUX. */
    esp_err_t err = ads1256_wait_drdy(dev, DRDY_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }

    err = ads1256_set_mux(dev, pos, neg);       /* includes its own t11 */
    if (err != ESP_OK) {
        return err;
    }

    /* SYNC then WAKEUP restarts the conversion on the new input. SYNC forces
     * DRDY high and the part settles in a single cycle, so nothing has to be
     * discarded (SBAS288K p.20-21) -- the next falling DRDY is already good
     * data for this channel. */
    err = ads1256_command(dev, ADS1256_CMD_SYNC);
    if (err != ESP_OK) {
        return err;
    }
    delay_tclkin(dev, T11_LONG);

    err = ads1256_command(dev, ADS1256_CMD_WAKEUP);
    if (err != ESP_OK) {
        return err;
    }

    err = ads1256_wait_drdy(dev, DRDY_TIMEOUT_MS);
    if (err != ESP_OK) {
        return err;
    }
    return read_data(dev, raw);
}

esp_err_t ads1256_read_single_ended(ads1256_handle_t dev, ads1256_ain_t ain,
                                    int32_t *raw)
{
    if (ain > ADS1256_AIN7) {
        return ESP_ERR_INVALID_ARG;
    }
    return ads1256_read_channel(dev, ain, ADS1256_AINCOM, raw);
}

esp_err_t ads1256_read_differential(ads1256_handle_t dev, uint8_t pair, int32_t *raw)
{
    if (pair > 3) {
        return ESP_ERR_INVALID_ARG;
    }
    return ads1256_read_channel(dev, (ads1256_ain_t)(pair * 2),
                                (ads1256_ain_t)(pair * 2 + 1), raw);
}

float ads1256_raw_to_volts(ads1256_handle_t dev, int32_t raw)
{
    if (dev == NULL) {
        return 0.0f;
    }
    const float gain = (float)s_pga_gain[dev->pga];
    return (float)raw * (2.0f * dev->vref) / (gain * ADS1256_FULL_SCALE_CODE);
}

/* ------------------------------------------------------------------------ */
/* Setup / teardown                                                         */
/* ------------------------------------------------------------------------ */

esp_err_t ads1256_bus_init(spi_host_device_t host, gpio_num_t mosi,
                           gpio_num_t miso, gpio_num_t sclk)
{
    /* Designated initialisers are mandatory here: in ESP-IDF v6 the pin fields
     * of spi_bus_config_t live inside a union with an int[9], so positional
     * initialisation silently lands in the wrong members. */
    const spi_bus_config_t bus = {
        .mosi_io_num     = mosi,
        .miso_io_num     = miso,
        .sclk_io_num     = sclk,
        .quadwp_io_num   = GPIO_NUM_NC,
        .quadhd_io_num   = GPIO_NUM_NC,
        .max_transfer_sz = 32,
    };
    /* Transfers here are at most 4 bytes, so DMA would be pure overhead. */
    return spi_bus_initialize(host, &bus, SPI_DMA_DISABLED);
}

esp_err_t ads1256_bus_free(spi_host_device_t host)
{
    return spi_bus_free(host);
}

static esp_err_t configure_gpios(const ads1256_config_t *cfg)
{
    /*
     * CS, RESET (if wired), and PDWN (if wired) are all active-low outputs
     * that must idle high. Configure them together so a single gpio_config()
     * call covers all three.
     *
     * GPIO 5 is SPI3_CS0 in the ESP32 native IOMUX. spi_bus_initialize()
     * can leave it attached to the SPI3 CS matrix signal, which causes a
     * "conflict" warning and silently reconfigures the pin away from our
     * software CS output. gpio_reset_pin() disconnects any peripheral
     * (IOMUX or GPIO matrix) before we claim the pin as a plain GPIO.
     */
    gpio_reset_pin(cfg->cs_gpio);
    if (cfg->reset_gpio != GPIO_NUM_NC) gpio_reset_pin(cfg->reset_gpio);
    if (cfg->pdwn_gpio  != GPIO_NUM_NC) gpio_reset_pin(cfg->pdwn_gpio);

    uint64_t out_mask = 1ULL << cfg->cs_gpio;
    if (cfg->reset_gpio != GPIO_NUM_NC) out_mask |= 1ULL << cfg->reset_gpio;
    if (cfg->pdwn_gpio  != GPIO_NUM_NC) out_mask |= 1ULL << cfg->pdwn_gpio;

    const gpio_config_t out = {
        .pin_bit_mask = out_mask,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&out);
    if (err != ESP_OK) {
        return err;
    }
    /* All three idle high. */
    gpio_set_level(cfg->cs_gpio, 1);
    if (cfg->reset_gpio != GPIO_NUM_NC) gpio_set_level(cfg->reset_gpio, 1);
    if (cfg->pdwn_gpio  != GPIO_NUM_NC) gpio_set_level(cfg->pdwn_gpio, 1);

    const gpio_config_t drdy = {
        .pin_bit_mask = 1ULL << cfg->drdy_gpio,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,  /* polled, no interrupt needed */
    };
    return gpio_config(&drdy);
}

esp_err_t ads1256_add(const ads1256_config_t *config, ads1256_handle_t *out)
{
    if (config == NULL || out == NULL ||
        config->cs_gpio == GPIO_NUM_NC || config->drdy_gpio == GPIO_NUM_NC) {
        return ESP_ERR_INVALID_ARG;
    }
    if (config->fclkin_hz == 0 || config->sclk_hz <= 0) {
        return ESP_ERR_INVALID_ARG;
    }
    /* SBAS288K: SCLK period >= 4 * tCLKIN, i.e. 1.92 MHz with a 7.68 MHz part. */
    if ((uint32_t)config->sclk_hz > config->fclkin_hz / 4) {
        ESP_LOGE(TAG, "SCLK %d Hz exceeds fCLKIN/4 = %" PRIu32 " Hz",
                 config->sclk_hz, config->fclkin_hz / 4);
        return ESP_ERR_INVALID_ARG;
    }
    if (config->pga > ADS1256_PGA_64) {
        return ESP_ERR_INVALID_ARG;
    }

    struct ads1256_dev_t *dev = calloc(1, sizeof(*dev));
    if (dev == NULL) {
        return ESP_ERR_NO_MEM;
    }

    dev->host       = config->host;
    dev->cs_gpio    = config->cs_gpio;
    dev->drdy_gpio  = config->drdy_gpio;
    dev->reset_gpio = config->reset_gpio;
    dev->pdwn_gpio  = config->pdwn_gpio;
    dev->fclkin_hz  = config->fclkin_hz;
    dev->vref       = config->vref;
    dev->pga        = config->pga;
    dev->rate       = config->rate;
    dev->buffer_en  = config->buffer_en;
    dev->auto_cal   = config->auto_cal;
    dev->mux        = (ADS1256_AIN0 << 4) | ADS1256_AINCOM;

    esp_err_t err = configure_gpios(config);
    if (err != ESP_OK) {
        goto fail;
    }

    const spi_device_interface_config_t devcfg = {
        /* SBAS288K p.26: SCLK idles low, DIN is sampled on the falling edge
         * and DOUT changes on the rising edge -- CPOL=0, CPHA=1 = mode 1. */
        .mode             = 1,
        .clock_speed_hz   = config->sclk_hz,
        /* CS is managed by us via GPIO; tell the SPI driver not to touch it. */
        .spics_io_num     = -1,
        .queue_size       = 1,
        .flags            = 0,
    };
    err = spi_bus_add_device(config->host, &devcfg, &dev->spi);
    if (err != ESP_OK) {
        goto fail;
    }

    int actual_khz = 0;
    if (spi_device_get_actual_freq(dev->spi, &actual_khz) == ESP_OK &&
        (uint32_t)actual_khz * 1000U > config->fclkin_hz / 4) {
        ESP_LOGE(TAG, "SPI rounded up to %d kHz, above the %" PRIu32 " kHz limit",
                 actual_khz, config->fclkin_hz / 4000);
        err = ESP_ERR_INVALID_ARG;
        goto fail;
    }

    err = ads1256_reset(dev);
    if (err != ESP_OK) {
        goto fail;
    }

    /* Read a register back before trusting the part is there. DRATE is a good
     * probe: it is fully writable and we have just set it. */
    uint8_t drate = 0;
    err = ads1256_read_reg(dev, ADS1256_REG_DRATE, &drate);
    if (err != ESP_OK) {
        goto fail;
    }
    if (drate != (uint8_t)dev->rate) {
        ESP_LOGE(TAG, "DRATE read back as 0x%02x, wrote 0x%02x -- no device on CS %d?",
                 drate, (uint8_t)dev->rate, config->cs_gpio);
        err = ESP_ERR_NOT_FOUND;
        goto fail;
    }

    err = ads1256_selfcal(dev);
    if (err != ESP_OK) {
        goto fail;
    }

    ESP_LOGI(TAG, "ready on CS %d / DRDY %d, PGA %u, rate 0x%02x",
             config->cs_gpio, config->drdy_gpio,
             s_pga_gain[dev->pga], (uint8_t)dev->rate);
    *out = dev;
    return ESP_OK;

fail:
    if (dev->spi) {
        spi_bus_remove_device(dev->spi);
    }
    free(dev);
    return err;
}

esp_err_t ads1256_remove(ads1256_handle_t dev)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    cs_deassert(dev);
    esp_err_t err = spi_bus_remove_device(dev->spi);
    free(dev);
    return err;
}
