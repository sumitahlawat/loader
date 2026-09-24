/*
 * Custom application service, advertised alongside the OTA service.
 *
 *   Service  5f6d0001-9b3d-4c1e-8a77-2e1c7f4d9b60
 *     5f6d0002-...  VERSION   read            6 raw bytes, 00 00 00 00 00 01
 *     5f6d0003-...  CONTROL   write + wr-nr   up to 64 bytes from the client
 *     5f6d0004-...  STATUS    notify          uint32 LE counter, 1 Hz
 *
 * Each characteristic carries a 0x2901 user description so it is readable in
 * nRF Connect and similar tools without a lookup table.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "host/ble_uuid.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CUSTOM_SVC_VERSION_LEN      6
#define CUSTOM_SVC_WRITE_MAX_LEN    64

/* Register the service and start the notification task. Call after
 * nimble_port_init() and before nimble_port_freertos_init(). */
esp_err_t custom_svc_init(void);

/* The 128-bit service UUID, for the scan response. */
const ble_uuid128_t *custom_svc_uuid(void);

/* --- link state, driven by the GAP event handler in ble_ota_gatts.c ------- */
void custom_svc_on_connect(uint16_t conn_handle);
void custom_svc_on_disconnect(void);

/* Returns true if attr_handle belonged to this service. */
bool custom_svc_on_subscribe(uint16_t attr_handle, bool notify, bool indicate);

/* --- values -------------------------------------------------------------- */

/* Overwrite the version exposed by the read characteristic. Read-only over
 * BLE; this is the local way to change it, e.g. after an OTA. */
void custom_svc_set_version(const uint8_t version[CUSTOM_SVC_VERSION_LEN]);
void custom_svc_get_version(uint8_t out[CUSTOM_SVC_VERSION_LEN]);

/* Most recent payload written by the client. Returns the length copied. */
uint16_t custom_svc_get_last_write(uint8_t *out, uint16_t out_size);

/* Send an arbitrary payload on the notify characteristic. Safe to call from
 * any task; a no-op when nobody is subscribed. */
int custom_svc_notify(const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif
