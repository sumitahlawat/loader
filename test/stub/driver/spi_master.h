#pragma once
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/gpio.h"

typedef enum { SPI1_HOST = 0, SPI2_HOST = 1, SPI3_HOST = 2, SPI_HOST_MAX } spi_host_device_t;
typedef enum { SPI_DMA_DISABLED = 0, SPI_DMA_CH_AUTO = 3 } spi_dma_chan_t;

#define SPI_TRANS_CS_KEEP_ACTIVE (1 << 8)

typedef struct {
    int mosi_io_num, miso_io_num, sclk_io_num, quadwp_io_num, quadhd_io_num;
    int max_transfer_sz;
    uint32_t flags;
} spi_bus_config_t;

typedef struct {
    uint8_t command_bits, address_bits, dummy_bits, mode;
    uint16_t duty_cycle_pos, cs_ena_pretrans;
    uint8_t cs_ena_posttrans;
    int clock_speed_hz, input_delay_ns, spics_io_num;
    uint32_t flags;
    int queue_size;
} spi_device_interface_config_t;

typedef struct {
    uint32_t flags;
    uint16_t cmd;
    uint64_t addr;
    size_t length, rxlength;
    void *user;
    const void *tx_buffer;
    void *rx_buffer;
} spi_transaction_t;

typedef struct spi_device_t *spi_device_handle_t;

esp_err_t spi_bus_initialize(spi_host_device_t h, const spi_bus_config_t *c, spi_dma_chan_t d);
esp_err_t spi_bus_free(spi_host_device_t h);
esp_err_t spi_bus_add_device(spi_host_device_t h, const spi_device_interface_config_t *c, spi_device_handle_t *out);
esp_err_t spi_bus_remove_device(spi_device_handle_t d);
esp_err_t spi_device_polling_transmit(spi_device_handle_t d, spi_transaction_t *t);
esp_err_t spi_device_acquire_bus(spi_device_handle_t d, uint32_t wait);
void      spi_device_release_bus(spi_device_handle_t d);
esp_err_t spi_device_get_actual_freq(spi_device_handle_t d, int *freq_khz);
