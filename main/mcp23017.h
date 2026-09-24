/*
 * MCP23017 -- 16-bit I2C GPIO expander.
 *
 * Polled driver: ports, pins, direction, pull-ups and polarity. The interrupt
 * registers are not wired to an ESP32 ISR, but they are named below and
 * reachable through mcp23017_read_reg() / mcp23017_write_reg() if you want to
 * add that later.
 *
 * Register addresses here are the IOCON.BANK = 0 map (the power-on default),
 * where the A and B registers are interleaved. mcp23017_add() forces BANK = 0
 * before doing anything else, so a part left in BANK = 1 by earlier firmware
 * still comes up correctly.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Register map, IOCON.BANK = 0. */
#define MCP23017_REG_IODIRA     0x00    /* 1 = input (power-on default 0xFF) */
#define MCP23017_REG_IODIRB     0x01
#define MCP23017_REG_IPOLA      0x02    /* 1 = invert the value read back    */
#define MCP23017_REG_IPOLB      0x03
#define MCP23017_REG_GPINTENA   0x04    /* interrupt-on-change enable        */
#define MCP23017_REG_GPINTENB   0x05
#define MCP23017_REG_DEFVALA    0x06
#define MCP23017_REG_DEFVALB    0x07
#define MCP23017_REG_INTCONA    0x08
#define MCP23017_REG_INTCONB    0x09
#define MCP23017_REG_IOCON      0x0A    /* also mirrored at 0x0B             */
#define MCP23017_REG_IOCON_ALT  0x0B
#define MCP23017_REG_GPPUA      0x0C    /* 1 = 100k pull-up                  */
#define MCP23017_REG_GPPUB      0x0D
#define MCP23017_REG_INTFA      0x0E    /* which pin caused the interrupt    */
#define MCP23017_REG_INTFB      0x0F
#define MCP23017_REG_INTCAPA    0x10    /* port state at interrupt time      */
#define MCP23017_REG_INTCAPB    0x11
#define MCP23017_REG_GPIOA      0x12
#define MCP23017_REG_GPIOB      0x13
#define MCP23017_REG_OLATA      0x14    /* output latch                      */
#define MCP23017_REG_OLATB      0x15

/* IOCON bits. */
#define MCP23017_IOCON_BANK     (1u << 7)
#define MCP23017_IOCON_MIRROR   (1u << 6)
#define MCP23017_IOCON_SEQOP    (1u << 5)   /* 1 = disable address increment */
#define MCP23017_IOCON_DISSLW   (1u << 4)
#define MCP23017_IOCON_HAEN     (1u << 3)   /* MCP23S17 only                 */
#define MCP23017_IOCON_ODR      (1u << 2)
#define MCP23017_IOCON_INTPOL   (1u << 1)

typedef enum {
    MCP23017_PORTA = 0,
    MCP23017_PORTB = 1,
} mcp23017_port_t;

typedef struct mcp23017_dev_t *mcp23017_handle_t;

typedef struct {
    i2c_master_bus_handle_t bus;
    uint16_t address;           /* 0x20..0x27, set by the A2/A1/A0 pins */
    uint32_t scl_speed_hz;      /* 100000 or 400000; the part tolerates 1.7 MHz */
    int      timeout_ms;        /* per transfer; -1 waits forever */
} mcp23017_config_t;

#define MCP23017_CONFIG_DEFAULT() (mcp23017_config_t){  \
    .bus          = NULL,                               \
    .address      = 0x20,                               \
    .scl_speed_hz = 400000,                             \
    .timeout_ms   = 100,                                \
}

/* Probes the device, forces IOCON.BANK = 0, then resets it to the power-on
 * state: both ports inputs, no pull-ups, no inversion, interrupts disabled. */
esp_err_t mcp23017_add(const mcp23017_config_t *config, mcp23017_handle_t *out);
esp_err_t mcp23017_remove(mcp23017_handle_t dev);

/* --- direction, pull-ups, polarity --- (bit set = input / pulled up / inverted) */
esp_err_t mcp23017_set_direction(mcp23017_handle_t dev, mcp23017_port_t port, uint8_t input_mask);
esp_err_t mcp23017_get_direction(mcp23017_handle_t dev, mcp23017_port_t port, uint8_t *input_mask);
esp_err_t mcp23017_set_pullups(mcp23017_handle_t dev, mcp23017_port_t port, uint8_t mask);
esp_err_t mcp23017_set_polarity(mcp23017_handle_t dev, mcp23017_port_t port, uint8_t mask);
esp_err_t mcp23017_set_pin_direction(mcp23017_handle_t dev, mcp23017_port_t port,
                                     uint8_t pin, bool input);

/* --- data --- */
esp_err_t mcp23017_read_port(mcp23017_handle_t dev, mcp23017_port_t port, uint8_t *value);
esp_err_t mcp23017_write_port(mcp23017_handle_t dev, mcp23017_port_t port, uint8_t value);
esp_err_t mcp23017_read_pin(mcp23017_handle_t dev, mcp23017_port_t port,
                            uint8_t pin, bool *level);
esp_err_t mcp23017_write_pin(mcp23017_handle_t dev, mcp23017_port_t port,
                             uint8_t pin, bool level);

/* Both ports in one transfer: port A in the low byte, port B in the high byte. */
esp_err_t mcp23017_read_all(mcp23017_handle_t dev, uint16_t *value);
esp_err_t mcp23017_write_all(mcp23017_handle_t dev, uint16_t value);

/* --- escape hatch, including the interrupt registers --- */
esp_err_t mcp23017_read_reg(mcp23017_handle_t dev, uint8_t reg, uint8_t *value);
esp_err_t mcp23017_write_reg(mcp23017_handle_t dev, uint8_t reg, uint8_t value);
esp_err_t mcp23017_read_regs(mcp23017_handle_t dev, uint8_t reg, uint8_t *buf, size_t n);

#ifdef __cplusplus
}
#endif
