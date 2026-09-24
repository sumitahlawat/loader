/*
 * ADS1256 -- TI 24-bit delta-sigma ADC, SPI.
 *
 * Register values, opcodes and timings below are from datasheet SBAS288K.
 * Section references in the comments point back at it.
 *
 * Wiring notes for the two-device setup this project targets:
 *   - DOUT goes high-impedance whenever CS is high (SBAS288K p.26 and the t9
 *     note), so both parts can share MOSI/MISO/SCLK with their own CS lines.
 *   - DRDY is a plain push-pull output with no documented high-Z state, so each
 *     part needs its own DRDY GPIO. Do not wire-OR them.
 *   - Do not use RDATAC if you ever tie DIN and DOUT together (p.29).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ----------------------------------------------------------- Command set */
/* SBAS288K Table 24. */
#define ADS1256_CMD_WAKEUP      0x00
#define ADS1256_CMD_RDATA       0x01
#define ADS1256_CMD_RDATAC      0x03
#define ADS1256_CMD_SDATAC      0x0F
#define ADS1256_CMD_RREG        0x10    /* | reg, then (count-1) */
#define ADS1256_CMD_WREG        0x50    /* | reg, then (count-1), then data */
#define ADS1256_CMD_SELFCAL     0xF0
#define ADS1256_CMD_SELFOCAL    0xF1
#define ADS1256_CMD_SELFGCAL    0xF2
#define ADS1256_CMD_SYSOCAL     0xF3
#define ADS1256_CMD_SYSGCAL     0xF4
#define ADS1256_CMD_SYNC        0xFC
#define ADS1256_CMD_STANDBY     0xFD
#define ADS1256_CMD_RESET       0xFE

/* ---------------------------------------------------------- Register map */
/* SBAS288K Table 23. */
#define ADS1256_REG_STATUS      0x00
#define ADS1256_REG_MUX         0x01
#define ADS1256_REG_ADCON       0x02
#define ADS1256_REG_DRATE       0x03
#define ADS1256_REG_IO          0x04
#define ADS1256_REG_OFC0        0x05
#define ADS1256_REG_OFC1        0x06
#define ADS1256_REG_OFC2        0x07
#define ADS1256_REG_FSC0        0x08
#define ADS1256_REG_FSC1        0x09
#define ADS1256_REG_FSC2        0x0A
#define ADS1256_REG_COUNT       11

/* STATUS bits. Bits 7..4 are a factory ID and are read-only. */
#define ADS1256_STATUS_ORDER_LSB    (1u << 3)
#define ADS1256_STATUS_ACAL         (1u << 2)
#define ADS1256_STATUS_BUFEN        (1u << 1)
#define ADS1256_STATUS_DRDY         (1u << 0)   /* read-only, mirrors the pin */

/* ADCON CLK[1:0], bits 6..5. Only a RESET *pin* pulse restores these -- the
 * RESET command and the SCLK reset pattern leave them alone (p.27), so the
 * driver always writes ADCON explicitly after a reset. */
#define ADS1256_CLKOUT_OFF      (0u << 5)
#define ADS1256_CLKOUT_FCLKIN   (1u << 5)   /* power-on default */
#define ADS1256_CLKOUT_DIV2     (2u << 5)
#define ADS1256_CLKOUT_DIV4     (3u << 5)

/* ADCON SDCS[1:0], bits 4..3 -- sensor detect current sources.
 * (The SBAS288K prose says "Bits 4-2"; that is a typo, Table 23 has it as
 * bits 4-3 and PGA as bits 2-0.) */
#define ADS1256_SDCS_OFF        (0u << 3)
#define ADS1256_SDCS_0U5        (1u << 3)
#define ADS1256_SDCS_2U         (2u << 3)
#define ADS1256_SDCS_10U        (3u << 3)

/* --------------------------------------------------------------- Options */

/* ADCON PGA[2:0], bits 2..0. Full-scale input is +-2*Vref/gain. */
typedef enum {
    ADS1256_PGA_1  = 0,
    ADS1256_PGA_2  = 1,
    ADS1256_PGA_4  = 2,
    ADS1256_PGA_8  = 3,
    ADS1256_PGA_16 = 4,
    ADS1256_PGA_32 = 5,
    ADS1256_PGA_64 = 6,
} ads1256_pga_t;

/* DRATE codes, SBAS288K p.32. Rates are for fCLKIN = 7.68 MHz and scale
 * linearly with the crystal. Only these values are valid -- the datasheet
 * warns that anything else "may produce unpredictable results". */
typedef enum {
    ADS1256_RATE_30000SPS = 0xF0,   /* reset default */
    ADS1256_RATE_15000SPS = 0xE0,
    ADS1256_RATE_7500SPS  = 0xD0,
    ADS1256_RATE_3750SPS  = 0xC0,
    ADS1256_RATE_2000SPS  = 0xB0,
    ADS1256_RATE_1000SPS  = 0xA1,
    ADS1256_RATE_500SPS   = 0x92,
    ADS1256_RATE_100SPS   = 0x82,
    ADS1256_RATE_60SPS    = 0x72,
    ADS1256_RATE_50SPS    = 0x63,
    ADS1256_RATE_30SPS    = 0x53,
    ADS1256_RATE_25SPS    = 0x43,
    ADS1256_RATE_15SPS    = 0x33,
    ADS1256_RATE_10SPS    = 0x23,
    ADS1256_RATE_5SPS     = 0x13,
    ADS1256_RATE_2SPS5    = 0x03,
} ads1256_rate_t;

/* MUX nibble encoding. Any value with bit 3 set selects AINCOM. */
typedef enum {
    ADS1256_AIN0 = 0, ADS1256_AIN1, ADS1256_AIN2, ADS1256_AIN3,
    ADS1256_AIN4,     ADS1256_AIN5, ADS1256_AIN6, ADS1256_AIN7,
    ADS1256_AINCOM = 8,
} ads1256_ain_t;

typedef struct ads1256_dev_t *ads1256_handle_t;

typedef struct {
    spi_host_device_t host;         /* bus previously passed to ads1256_bus_init() */
    gpio_num_t  cs_gpio;
    gpio_num_t  drdy_gpio;
    gpio_num_t  reset_gpio;         /* GPIO_NUM_NC if the pin is tied high */
    gpio_num_t  pdwn_gpio;          /* SYNC/PDWN; GPIO_NUM_NC if tied high  */
    int         sclk_hz;            /* must be <= fclkin_hz / 4            */
    uint32_t    fclkin_hz;          /* crystal on XTAL1/CLKIN, e.g. 7680000 */
    float       vref;               /* volts on REFP-REFN, typically 2.5    */
    ads1256_pga_t  pga;
    ads1256_rate_t rate;
    bool        buffer_en;          /* STATUS.BUFEN -- analog input buffer  */
    bool        auto_cal;           /* STATUS.ACAL                          */
} ads1256_config_t;

#define ADS1256_CONFIG_DEFAULT() (ads1256_config_t){    \
    .host       = SPI3_HOST,                            \
    .cs_gpio    = GPIO_NUM_NC,                          \
    .drdy_gpio  = GPIO_NUM_NC,                          \
    .reset_gpio = GPIO_NUM_NC,                          \
    .pdwn_gpio  = GPIO_NUM_NC,                          \
    .sclk_hz    = 1700000,                              \
    .fclkin_hz  = 7680000,                              \
    .vref       = 2.5f,                                 \
    .pga        = ADS1256_PGA_1,                        \
    .rate       = ADS1256_RATE_1000SPS,                 \
    .buffer_en  = true,                                 \
    .auto_cal   = true,                                 \
}

/* ------------------------------------------------------------------- API */

/* Initialise the shared SPI bus. Call once, before adding devices. Pass
 * GPIO_NUM_NC for quadwp/quadhd -- this is a plain 4-wire bus. */
esp_err_t ads1256_bus_init(spi_host_device_t host, gpio_num_t mosi,
                           gpio_num_t miso, gpio_num_t sclk);
esp_err_t ads1256_bus_free(spi_host_device_t host);

/* Attach one ADS1256. Resets it, writes the configuration and runs a
 * self-calibration before returning. */
esp_err_t ads1256_add(const ads1256_config_t *config, ads1256_handle_t *out);
esp_err_t ads1256_remove(ads1256_handle_t dev);

/* --- conversions ---------------------------------------------------------
 *
 * Each read sets the MUX, issues SYNC + WAKEUP to restart the conversion, then
 * waits for DRDY and reads the result. That costs roughly two conversion
 * periods per sample, and in exchange the value returned always belongs to the
 * channel just requested. (The faster pipelined sequence in SBAS288K Figure 19
 * returns the *previous* channel's conversion, which is a well-known way to
 * end up with every reading attributed to the wrong input.)
 */
esp_err_t ads1256_read_channel(ads1256_handle_t dev, ads1256_ain_t pos,
                               ads1256_ain_t neg, int32_t *raw);

/* Single-ended: AINx against AINCOM. */
esp_err_t ads1256_read_single_ended(ads1256_handle_t dev, ads1256_ain_t ain,
                                    int32_t *raw);

/* Differential pair 0..3 -> AIN0-AIN1, AIN2-AIN3, AIN4-AIN5, AIN6-AIN7. */
esp_err_t ads1256_read_differential(ads1256_handle_t dev, uint8_t pair,
                                    int32_t *raw);

/* Convert a raw code using the handle's Vref and current PGA:
 *   volts = raw * 2 * Vref / (gain * (2^23 - 1)) */
float ads1256_raw_to_volts(ads1256_handle_t dev, int32_t raw);

/* --- configuration ------------------------------------------------------- */
esp_err_t ads1256_set_pga(ads1256_handle_t dev, ads1256_pga_t pga);
esp_err_t ads1256_set_rate(ads1256_handle_t dev, ads1256_rate_t rate);
esp_err_t ads1256_set_mux(ads1256_handle_t dev, ads1256_ain_t pos, ads1256_ain_t neg);

/* --- low level ----------------------------------------------------------- */
esp_err_t ads1256_read_reg(ads1256_handle_t dev, uint8_t reg, uint8_t *value);
esp_err_t ads1256_write_reg(ads1256_handle_t dev, uint8_t reg, uint8_t value);
esp_err_t ads1256_read_regs(ads1256_handle_t dev, uint8_t reg, uint8_t *buf, size_t n);
esp_err_t ads1256_command(ads1256_handle_t dev, uint8_t opcode);

/* Reset via the RESET pin when one is configured, otherwise the 0xFE command,
 * then rewrite the full configuration. */
esp_err_t ads1256_reset(ads1256_handle_t dev);

/* Self offset + gain calibration. Blocks until DRDY falls. Recommended after
 * changing the data rate, PGA or buffer setting. */
esp_err_t ads1256_selfcal(ads1256_handle_t dev);

esp_err_t ads1256_standby(ads1256_handle_t dev);
esp_err_t ads1256_wakeup(ads1256_handle_t dev);

/* Block until DRDY goes low. Interrupt-driven; returns ESP_ERR_TIMEOUT. */
esp_err_t ads1256_wait_drdy(ads1256_handle_t dev, int timeout_ms);

#ifdef __cplusplus
}
#endif
