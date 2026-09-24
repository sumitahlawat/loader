#pragma once
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
#define OTA_WITH_SEQUENTIAL_WRITES 0xfffffffeU
typedef uint32_t esp_ota_handle_t;
typedef struct { uint32_t address; uint32_t size; const char *label; } esp_partition_t;
const esp_partition_t *esp_ota_get_next_update_partition(const esp_partition_t *p);
esp_err_t esp_ota_begin(const esp_partition_t *p, size_t sz, esp_ota_handle_t *h);
esp_err_t esp_ota_write(esp_ota_handle_t h, const void *d, size_t n);
esp_err_t esp_ota_end(esp_ota_handle_t h);
esp_err_t esp_ota_abort(esp_ota_handle_t h);
esp_err_t esp_ota_set_boot_partition(const esp_partition_t *p);
