/*
 * Espressif BLE OTA profile (GATT service 0x8018) -- shared definitions.
 *
 * Wire format, as implemented by esp-iot-solution's ble_ota_raw profile and by
 * the EspressifApps/esp-ble-ota-android client:
 *
 *   Service 0x8018
 *     0x8020 RECV_FW      write / write-no-rsp / notify / indicate
 *     0x8021 PROGRESS_BAR read / notify / indicate
 *     0x8022 COMMAND      write / write-no-rsp / notify / indicate
 *     0x8023 CUSTOMER     write / write-no-rsp / notify / indicate
 *
 *   Command packet (0x8022), always exactly 20 bytes, little-endian:
 *     [0..1]   command id      0x0001 START, 0x0002 STOP, 0x0003 ACK
 *     [2..5]   firmware length (START only)
 *     [6..17]  zero padding
 *     [18..19] CRC-16/XMODEM over bytes 0..17
 *
 *   Firmware packet (0x8020):
 *     [0..1]   sector index, LE
 *     [2]      packet sequence within the sector; 0xFF marks the last packet
 *     [3..]    payload. On the 0xFF packet the payload still carries real
 *              firmware bytes, followed by a trailing LE CRC-16 of the whole
 *              accumulated sector (which may be shorter than 4096 for the last
 *              sector of the image).
 *
 *   Firmware ACK (notify/indicate on 0x8020), 20 bytes:
 *     [0..1]   sector index just handled, LE  <-- the client matches this
 *              against its own monotonic counter and aborts on a mismatch
 *     [2..3]   status, LE
 *     [4..5]   sector index the device expects next, LE
 *     [18..19] CRC-16/XMODEM over bytes 0..17
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ UUIDs */
#define BLE_OTA_SVC_UUID16          0x8018
#define BLE_OTA_CHR_RECV_FW         0x8020
#define BLE_OTA_CHR_PROGRESS_BAR    0x8021
#define BLE_OTA_CHR_COMMAND         0x8022
#define BLE_OTA_CHR_CUSTOMER        0x8023

/* ---------------------------------------------------------------- Sizing */
#define BLE_OTA_SECTOR_SIZE         4096
#define BLE_OTA_CMD_PACKET_LEN      20
#define BLE_OTA_FW_ACK_LEN          20
#define BLE_OTA_CRC_DATA_LEN        18      /* CRC covers bytes 0..17 */
#define BLE_OTA_FW_HDR_LEN          3       /* sector(2) + sequence(1)  */
#define BLE_OTA_ATT_MAX_LEN         512

/* -------------------------------------------------------------- Commands */
#define BLE_OTA_CMD_START           0x0001
#define BLE_OTA_CMD_STOP            0x0002
#define BLE_OTA_CMD_ACK             0x0003

#define BLE_OTA_CMD_ACK_ACCEPT      0x0000
#define BLE_OTA_CMD_ACK_REJECT      0x0001

/* --------------------------------------------------- Firmware ACK status */
#define BLE_OTA_FW_ACK_SUCCESS      0x0000
#define BLE_OTA_FW_ACK_CRC_ERR      0x0001
#define BLE_OTA_FW_ACK_INDEX_ERR    0x0002
#define BLE_OTA_FW_ACK_LEN_ERR      0x0003

/* ------------------------------------------------- Transport (GATT side) */

/* Logical channel identifiers, used to index the subscription/handle tables. */
typedef enum {
    BLE_OTA_CH_RECV_FW = 0,
    BLE_OTA_CH_PROGRESS,
    BLE_OTA_CH_COMMAND,
    BLE_OTA_CH_CUSTOMER,
    BLE_OTA_CH_MAX,
} ble_ota_ch_t;

/* Bring up NimBLE, register the OTA + DIS services and start advertising. */
esp_err_t ble_ota_gatts_start(void);

/*
 * Send on one of the OTA characteristics. Uses INDICATE when the peer
 * subscribed for indications (the Android app does), NOTIFY otherwise, and
 * retries for a bounded time while an earlier indication is still awaiting
 * confirmation. Must be called from the OTA task, never from the NimBLE host
 * task -- it sleeps.
 */
int ble_ota_tx(ble_ota_ch_t ch, const uint8_t *data, uint16_t len);

/* True while a client is connected. */
bool ble_ota_is_connected(void);

/* --- advertising window -------------------------------------------------- */

/* True while the radio is discoverable. */
bool ble_ota_adv_active(void);

/*
 * Reopen the advertising window for another `window_ms` from now (0 = leave it
 * open indefinitely) and start advertising again if nothing is connected.
 * Wire this to a button if you want an update window on demand rather than
 * only at power-on.
 */
esp_err_t ble_ota_adv_reopen(uint32_t window_ms);

/* Close the window immediately and stop advertising. */
esp_err_t ble_ota_adv_close(void);

/* ------------------------------------------------- Protocol engine (OTA) */

/* Creates the inbound queue and the OTA task. Call before ble_ota_gatts_start(). */
esp_err_t ble_ota_proto_start(void);

/* Called from the NimBLE host task; copies and enqueues, never blocks. */
void ble_ota_proto_enqueue(ble_ota_ch_t ch, const uint8_t *data, uint16_t len);

/* Called from the NimBLE host task on link loss; aborts any transfer. */
void ble_ota_proto_on_disconnect(void);

/* Current progress, packed for a GATT read of 0x8021: [0] = 0..100, [1] = 0..99. */
void ble_ota_proto_get_progress(uint8_t out[2]);

/*
 * True between an accepted START and the point where the image is complete --
 * i.e. a transfer is part-written. Read from the NimBLE host task on
 * disconnect to decide whether to reopen the advertising window.
 */
bool ble_ota_proto_transfer_active(void);

/* CRC-16/XMODEM: poly 0x1021, init 0x0000, no reflection, no final XOR. */
uint16_t ble_ota_crc16(const uint8_t *buf, uint16_t len);

#ifdef __cplusplus
}
#endif
