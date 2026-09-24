/*
 * MCP23017 driver on the ESP-IDF v6.1 i2c_master API.
 *
 * Two details that are easy to get wrong and are handled here:
 *
 * 1. IOCON.BANK decides the entire register map. If the part is still in
 *    BANK = 1 from earlier firmware, every address below points somewhere
 *    else. mcp23017_add() writes to 0x05 first, which is IOCON in the BANK = 1
 *    map and harmlessly GPINTENB in the BANK = 0 map, so the part ends up in
 *    BANK = 0 either way before anything else is touched.
 *
 * 2. Read-modify-write on a single pin goes through OLAT, not GPIO. Reading
 *    GPIO returns the pin state, which for an output driving a loaded or
 *    contended net is not necessarily what was written -- feeding that back
 *    into a write is how outputs mysteriously flip.
 */

#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"

#include "mcp23017.h"

static const char *TAG = "mcp23017";

struct mcp23017_dev_t {
    i2c_master_dev_handle_t i2c;
    int                     timeout_ms;
};

/* Port A registers are even, port B odd, so +port indexes the pair. */
static inline uint8_t reg_for(uint8_t reg_a, mcp23017_port_t port)
{
    return (uint8_t)(reg_a + (uint8_t)port);
}

/* ------------------------------------------------------------- raw access */

esp_err_t mcp23017_write_reg(mcp23017_handle_t dev, uint8_t reg, uint8_t value)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint8_t frame[2] = { reg, value };
    return i2c_master_transmit(dev->i2c, frame, sizeof(frame), dev->timeout_ms);
}

esp_err_t mcp23017_read_regs(mcp23017_handle_t dev, uint8_t reg, uint8_t *buf, size_t n)
{
    if (dev == NULL || buf == NULL || n == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    return i2c_master_transmit_receive(dev->i2c, &reg, 1, buf, n, dev->timeout_ms);
}

esp_err_t mcp23017_read_reg(mcp23017_handle_t dev, uint8_t reg, uint8_t *value)
{
    return mcp23017_read_regs(dev, reg, value, 1);
}

/* Read-modify-write one bit of a register. */
static esp_err_t update_bit(mcp23017_handle_t dev, uint8_t reg, uint8_t pin, bool set)
{
    uint8_t value = 0;
    esp_err_t err = mcp23017_read_reg(dev, reg, &value);
    if (err != ESP_OK) {
        return err;
    }
    const uint8_t bit = (uint8_t)(1u << pin);
    const uint8_t updated = set ? (uint8_t)(value | bit) : (uint8_t)(value & ~bit);
    if (updated == value) {
        return ESP_OK;
    }
    return mcp23017_write_reg(dev, reg, updated);
}

/* ------------------------------------------------ direction / pulls / pol */

esp_err_t mcp23017_set_direction(mcp23017_handle_t dev, mcp23017_port_t port,
                                 uint8_t input_mask)
{
    return mcp23017_write_reg(dev, reg_for(MCP23017_REG_IODIRA, port), input_mask);
}

esp_err_t mcp23017_get_direction(mcp23017_handle_t dev, mcp23017_port_t port,
                                 uint8_t *input_mask)
{
    return mcp23017_read_reg(dev, reg_for(MCP23017_REG_IODIRA, port), input_mask);
}

esp_err_t mcp23017_set_pullups(mcp23017_handle_t dev, mcp23017_port_t port, uint8_t mask)
{
    return mcp23017_write_reg(dev, reg_for(MCP23017_REG_GPPUA, port), mask);
}

esp_err_t mcp23017_set_polarity(mcp23017_handle_t dev, mcp23017_port_t port, uint8_t mask)
{
    return mcp23017_write_reg(dev, reg_for(MCP23017_REG_IPOLA, port), mask);
}

esp_err_t mcp23017_set_pin_direction(mcp23017_handle_t dev, mcp23017_port_t port,
                                     uint8_t pin, bool input)
{
    if (pin > 7) {
        return ESP_ERR_INVALID_ARG;
    }
    return update_bit(dev, reg_for(MCP23017_REG_IODIRA, port), pin, input);
}

/* ---------------------------------------------------------------- data io */

esp_err_t mcp23017_read_port(mcp23017_handle_t dev, mcp23017_port_t port, uint8_t *value)
{
    return mcp23017_read_reg(dev, reg_for(MCP23017_REG_GPIOA, port), value);
}

esp_err_t mcp23017_write_port(mcp23017_handle_t dev, mcp23017_port_t port, uint8_t value)
{
    /* Writing GPIO writes the output latch; writing OLAT directly is
     * equivalent and states the intent more clearly. */
    return mcp23017_write_reg(dev, reg_for(MCP23017_REG_OLATA, port), value);
}

esp_err_t mcp23017_read_pin(mcp23017_handle_t dev, mcp23017_port_t port,
                            uint8_t pin, bool *level)
{
    if (pin > 7 || level == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t value = 0;
    esp_err_t err = mcp23017_read_port(dev, port, &value);
    if (err == ESP_OK) {
        *level = (value & (1u << pin)) != 0;
    }
    return err;
}

esp_err_t mcp23017_write_pin(mcp23017_handle_t dev, mcp23017_port_t port,
                             uint8_t pin, bool level)
{
    if (pin > 7) {
        return ESP_ERR_INVALID_ARG;
    }
    return update_bit(dev, reg_for(MCP23017_REG_OLATA, port), pin, level);
}

/*
 * Both ports in one bus transaction. With IOCON.SEQOP = 0 the address pointer
 * auto-increments, and GPIOA/GPIOB are adjacent, so a 2-byte read starting at
 * GPIOA samples both ports back to back.
 */
esp_err_t mcp23017_read_all(mcp23017_handle_t dev, uint16_t *value)
{
    if (value == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t buf[2] = { 0 };
    esp_err_t err = mcp23017_read_regs(dev, MCP23017_REG_GPIOA, buf, sizeof(buf));
    if (err == ESP_OK) {
        *value = (uint16_t)(buf[0] | ((uint16_t)buf[1] << 8));
    }
    return err;
}

esp_err_t mcp23017_write_all(mcp23017_handle_t dev, uint16_t value)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint8_t frame[3] = {
        MCP23017_REG_OLATA,
        (uint8_t)(value & 0xFF),
        (uint8_t)(value >> 8),
    };
    return i2c_master_transmit(dev->i2c, frame, sizeof(frame), dev->timeout_ms);
}

/* ------------------------------------------------------ setup / teardown */

esp_err_t mcp23017_add(const mcp23017_config_t *config, mcp23017_handle_t *out)
{
    if (config == NULL || out == NULL || config->bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (config->address < 0x20 || config->address > 0x27) {
        ESP_LOGE(TAG, "address 0x%02x is outside the MCP23017 range 0x20-0x27",
                 config->address);
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = i2c_master_probe(config->bus, config->address, config->timeout_ms);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "no ACK from 0x%02x -- check A0/A1/A2, RESET and pull-ups",
                 config->address);
        return err;
    }

    struct mcp23017_dev_t *dev = calloc(1, sizeof(*dev));
    if (dev == NULL) {
        return ESP_ERR_NO_MEM;
    }
    dev->timeout_ms = config->timeout_ms;

    const i2c_device_config_t devcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = config->address,
        .scl_speed_hz    = config->scl_speed_hz,
    };
    err = i2c_master_bus_add_device(config->bus, &devcfg, &dev->i2c);
    if (err != ESP_OK) {
        free(dev);
        return err;
    }

    /* Force BANK = 0 whichever map we happen to be in -- see the file header. */
    err = mcp23017_write_reg(dev, 0x05, 0x00);
    if (err == ESP_OK) {
        err = mcp23017_write_reg(dev, MCP23017_REG_IOCON, 0x00);
    }

    /* Back to the power-on state so behaviour does not depend on what ran
     * before us: both ports inputs, no pull-ups, no inversion, no interrupts. */
    static const uint8_t defaults[][2] = {
        { MCP23017_REG_IODIRA,   0xFF }, { MCP23017_REG_IODIRB,   0xFF },
        { MCP23017_REG_IPOLA,    0x00 }, { MCP23017_REG_IPOLB,    0x00 },
        { MCP23017_REG_GPINTENA, 0x00 }, { MCP23017_REG_GPINTENB, 0x00 },
        { MCP23017_REG_GPPUA,    0x00 }, { MCP23017_REG_GPPUB,    0x00 },
        { MCP23017_REG_OLATA,    0x00 }, { MCP23017_REG_OLATB,    0x00 },
    };
    for (size_t i = 0; err == ESP_OK && i < sizeof(defaults) / sizeof(defaults[0]); i++) {
        err = mcp23017_write_reg(dev, defaults[i][0], defaults[i][1]);
    }

    /* Confirm we are really talking to an MCP23017 and the BANK dance landed:
     * IODIRA must now read back as the 0xFF we just wrote. */
    if (err == ESP_OK) {
        uint8_t iodira = 0;
        err = mcp23017_read_reg(dev, MCP23017_REG_IODIRA, &iodira);
        if (err == ESP_OK && iodira != 0xFF) {
            ESP_LOGE(TAG, "IODIRA read back 0x%02x, expected 0xFF", iodira);
            err = ESP_ERR_NOT_FOUND;
        }
    }

    if (err != ESP_OK) {
        i2c_master_bus_rm_device(dev->i2c);
        free(dev);
        return err;
    }

    ESP_LOGI(TAG, "ready at 0x%02x, %" PRIu32 " Hz", config->address, config->scl_speed_hz);
    *out = dev;
    return ESP_OK;
}

esp_err_t mcp23017_remove(mcp23017_handle_t dev)
{
    if (dev == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = i2c_master_bus_rm_device(dev->i2c);
    free(dev);
    return err;
}
