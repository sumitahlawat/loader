/*
 * Espressif BLE OTA (0x8018) protocol engine.
 *
 * The NimBLE host task only copies inbound ATT payloads onto a queue; every
 * decision, every flash write and every ACK happens on the OTA task below.
 * That matters because an indication cannot be re-sent until the peer confirms
 * the previous one, and waiting for that confirmation inside a host callback
 * would deadlock the host.
 */

#include <inttypes.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "ble_ota.h"

static const char *TAG = "ble_ota";

#define OTA_TASK_STACK          4096
#define OTA_TASK_PRIO           5
#define OTA_QUEUE_DEPTH         CONFIG_BLE_OTA_PKT_QUEUE_DEPTH

/* How long to wait for the client's STOP command after the image is complete
 * before rebooting anyway. */
#define OTA_REBOOT_GRACE_US     (5 * 1000 * 1000)
/* Short settle time after ACKing STOP, so the indication actually goes out. */
#define OTA_REBOOT_SETTLE_US    (600 * 1000)

typedef struct {
    ble_ota_ch_t ch;
    uint16_t     len;
    uint8_t     *data;
} ota_pkt_t;

typedef struct {
    bool                    running;      /* START accepted, transfer active  */
    bool                    complete;     /* image written and boot partition set */
    int64_t                 reboot_at;    /* esp_timer_get_time() deadline, 0 = none */

    uint32_t                fw_len;       /* from the START command           */
    uint32_t                recv_total;   /* bytes committed to flash         */

    uint16_t                cur_sector;   /* next sector index we expect      */
    uint8_t                 cur_packet;   /* next in-sector sequence expected */
    uint16_t                sector_off;   /* bytes accumulated in sector_buf  */

    esp_ota_handle_t        ota_handle;
    const esp_partition_t  *part;

    uint8_t                 progress[2];  /* [0] = 0..100, [1] = 0..99        */
    uint8_t                 sector_buf[BLE_OTA_SECTOR_SIZE];
} ota_ctx_t;

static ota_ctx_t     s_ctx;
static QueueHandle_t s_queue;

/* ------------------------------------------------------------------------ */
/* Little-endian helpers                                                    */
/* ------------------------------------------------------------------------ */

static inline uint16_t get_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t get_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void put_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

/*
 * CRC-16/XMODEM. Bit-by-bit, poly 0x1021, init 0x0000, no input or output
 * reflection, no final XOR. Byte-for-byte the same result as EspCRC16.java on
 * the client and crc16_ccitt() in esp_ble_ota_raw.c. CRC("123456789") = 0x31C3.
 */
uint16_t ble_ota_crc16(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0;

    while (len--) {
        crc ^= (uint16_t)(*buf++) << 8;
        for (int i = 0; i < 8; i++) {
            if (crc & 0x8000) {
                crc = (uint16_t)((crc << 1) ^ 0x1021);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

/* ------------------------------------------------------------------------ */
/* Outbound packets                                                         */
/* ------------------------------------------------------------------------ */

static void send_cmd_ack(uint16_t acked_cmd, uint16_t status)
{
    uint8_t ack[BLE_OTA_CMD_PACKET_LEN] = { 0 };

    put_u16_le(&ack[0], BLE_OTA_CMD_ACK);
    put_u16_le(&ack[2], acked_cmd);
    put_u16_le(&ack[4], status);
    put_u16_le(&ack[18], ble_ota_crc16(ack, BLE_OTA_CRC_DATA_LEN));

    ble_ota_tx(BLE_OTA_CH_COMMAND, ack, sizeof(ack));
}

/*
 * Byte 0..1 must carry the sector index that was just handled: the client keeps
 * its own monotonic counter and aborts the whole transfer if it does not match.
 */
static void send_fw_ack(uint16_t sector, uint16_t status, uint16_t expected)
{
    uint8_t ack[BLE_OTA_FW_ACK_LEN] = { 0 };

    put_u16_le(&ack[0], sector);
    put_u16_le(&ack[2], status);
    put_u16_le(&ack[4], expected);
    put_u16_le(&ack[18], ble_ota_crc16(ack, BLE_OTA_CRC_DATA_LEN));

    ble_ota_tx(BLE_OTA_CH_RECV_FW, ack, sizeof(ack));
}

static void update_progress(void)
{
    uint8_t integer = 0;
    uint8_t hundredths = 0;

    if (s_ctx.fw_len > 0) {
        uint64_t scaled = ((uint64_t)s_ctx.recv_total * 10000ULL) / s_ctx.fw_len;
        if (scaled > 10000ULL) {
            scaled = 10000ULL;
        }
        integer = (uint8_t)(scaled / 100);
        hundredths = (uint8_t)(scaled % 100);
    }

    if (integer == s_ctx.progress[0] && hundredths == s_ctx.progress[1]) {
        return;
    }

    const bool whole_percent_changed = (integer != s_ctx.progress[0]);
    s_ctx.progress[0] = integer;
    s_ctx.progress[1] = hundredths;

    /* One indication per whole percent keeps the ACK path clear. */
    if (whole_percent_changed) {
        ble_ota_tx(BLE_OTA_CH_PROGRESS, s_ctx.progress, sizeof(s_ctx.progress));
    }
}

void ble_ota_proto_get_progress(uint8_t out[2])
{
    out[0] = s_ctx.progress[0];
    out[1] = s_ctx.progress[1];
}

bool ble_ota_proto_transfer_active(void)
{
    /* Written only by the OTA task, read from the NimBLE host task. A plain
     * bool read is fine here: the value is only used to decide whether to
     * reopen advertising, and it is already stable by the time the host task
     * sees a disconnect (the abort is queued, not applied inline). */
    return s_ctx.running;
}

/* ------------------------------------------------------------------------ */
/* Transfer lifecycle                                                       */
/* ------------------------------------------------------------------------ */

static void ota_reset_state(void)
{
    s_ctx.running    = false;
    s_ctx.complete   = false;
    s_ctx.reboot_at  = 0;
    s_ctx.fw_len     = 0;
    s_ctx.recv_total = 0;
    s_ctx.cur_sector = 0;
    s_ctx.cur_packet = 0;
    s_ctx.sector_off = 0;
    s_ctx.ota_handle = 0;
    s_ctx.part       = NULL;
    s_ctx.progress[0] = 0;
    s_ctx.progress[1] = 0;
}

static void ota_abort(const char *reason)
{
    if (s_ctx.running && s_ctx.ota_handle != 0) {
        ESP_LOGW(TAG, "aborting OTA: %s", reason);
        esp_ota_abort(s_ctx.ota_handle);
    }
    ota_reset_state();
}

static void handle_start_cmd(const uint8_t *data)
{
    const uint32_t fw_len = get_u32_le(&data[2]);

    if (s_ctx.running) {
        ota_abort("new START received mid-transfer");
    }

    if (fw_len == 0) {
        ESP_LOGE(TAG, "START rejected: firmware length is zero");
        send_cmd_ack(BLE_OTA_CMD_START, BLE_OTA_CMD_ACK_REJECT);
        return;
    }

    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (part == NULL) {
        ESP_LOGE(TAG, "START rejected: no OTA partition available");
        send_cmd_ack(BLE_OTA_CMD_START, BLE_OTA_CMD_ACK_REJECT);
        return;
    }

    if (fw_len > part->size) {
        ESP_LOGE(TAG, "START rejected: image %" PRIu32 " B exceeds partition %" PRIu32 " B",
                 fw_len, (uint32_t)part->size);
        send_cmd_ack(BLE_OTA_CMD_START, BLE_OTA_CMD_ACK_REJECT);
        return;
    }

    /* OTA_WITH_SEQUENTIAL_WRITES erases as we go instead of erasing the whole
     * partition up front, so the client is not left waiting on the START ACK. */
    esp_ota_handle_t handle = 0;
    esp_err_t err = esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
        send_cmd_ack(BLE_OTA_CMD_START, BLE_OTA_CMD_ACK_REJECT);
        return;
    }

    ota_reset_state();
    s_ctx.running    = true;
    s_ctx.fw_len     = fw_len;
    s_ctx.ota_handle = handle;
    s_ctx.part       = part;

    ESP_LOGI(TAG, "OTA start: %" PRIu32 " bytes -> partition '%s' @ 0x%08" PRIx32,
             fw_len, part->label, (uint32_t)part->address);

    send_cmd_ack(BLE_OTA_CMD_START, BLE_OTA_CMD_ACK_ACCEPT);
}

static void handle_stop_cmd(void)
{
    send_cmd_ack(BLE_OTA_CMD_STOP, BLE_OTA_CMD_ACK_ACCEPT);

    if (s_ctx.complete) {
        ESP_LOGI(TAG, "STOP received, rebooting into the new image");
        s_ctx.reboot_at = esp_timer_get_time() + OTA_REBOOT_SETTLE_US;
    } else {
        ota_abort("STOP received before the image was complete");
    }
}

static void ota_finish(void)
{
    esp_err_t err = esp_ota_end(s_ctx.ota_handle);
    s_ctx.ota_handle = 0;
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_end failed: %s", esp_err_to_name(err));
        ota_reset_state();
        return;
    }

    err = esp_ota_set_boot_partition(s_ctx.part);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
        ota_reset_state();
        return;
    }

    s_ctx.running  = false;
    s_ctx.complete = true;
    /* Reboot even if the client never sends STOP. */
    s_ctx.reboot_at = esp_timer_get_time() + OTA_REBOOT_GRACE_US;

    ESP_LOGI(TAG, "OTA complete: %" PRIu32 " bytes verified, next boot = '%s'",
             s_ctx.recv_total, s_ctx.part->label);
}

/* ------------------------------------------------------------------------ */
/* Inbound handlers                                                         */
/* ------------------------------------------------------------------------ */

static void handle_command(const uint8_t *data, uint16_t len)
{
    if (len != BLE_OTA_CMD_PACKET_LEN) {
        ESP_LOGE(TAG, "command length %u, expected %d", len, BLE_OTA_CMD_PACKET_LEN);
        send_cmd_ack(len >= 2 ? get_u16_le(data) : 0, BLE_OTA_CMD_ACK_REJECT);
        return;
    }

    const uint16_t cmd = get_u16_le(&data[0]);
    const uint16_t recv_crc = get_u16_le(&data[18]);
    const uint16_t calc_crc = ble_ota_crc16(data, BLE_OTA_CRC_DATA_LEN);

    if (recv_crc != calc_crc) {
        ESP_LOGE(TAG, "command CRC mismatch: got 0x%04X, want 0x%04X", recv_crc, calc_crc);
        send_cmd_ack(cmd, BLE_OTA_CMD_ACK_REJECT);
        return;
    }

    switch (cmd) {
    case BLE_OTA_CMD_START:
        handle_start_cmd(data);
        break;
    case BLE_OTA_CMD_STOP:
        handle_stop_cmd();
        break;
    default:
        ESP_LOGW(TAG, "unknown command 0x%04X", cmd);
        send_cmd_ack(cmd, BLE_OTA_CMD_ACK_REJECT);
        break;
    }
}

static void handle_firmware(const uint8_t *data, uint16_t len)
{
    if (!s_ctx.running) {
        ESP_LOGW(TAG, "firmware packet before START, ignoring");
        return;
    }
    if (len <= BLE_OTA_FW_HDR_LEN) {
        send_fw_ack(0, BLE_OTA_FW_ACK_LEN_ERR, s_ctx.cur_sector);
        return;
    }

    const uint16_t sector   = get_u16_le(&data[0]);
    const uint8_t  sequence = data[2];
    const bool     last     = (sequence == 0xFF);

    const uint8_t *payload  = data + BLE_OTA_FW_HDR_LEN;
    uint16_t payload_len    = (uint16_t)(len - BLE_OTA_FW_HDR_LEN);
    uint16_t recv_crc       = 0;

    if (sector != s_ctx.cur_sector) {
        ESP_LOGE(TAG, "sector index %u, expected %u", sector, s_ctx.cur_sector);
        send_fw_ack(sector, BLE_OTA_FW_ACK_INDEX_ERR, s_ctx.cur_sector);
        return;
    }

    if (last) {
        /* Trailing two bytes are the CRC of the whole accumulated sector. */
        if (payload_len < 2) {
            send_fw_ack(sector, BLE_OTA_FW_ACK_LEN_ERR, s_ctx.cur_sector);
            return;
        }
        recv_crc = get_u16_le(&payload[payload_len - 2]);
        payload_len = (uint16_t)(payload_len - 2);
    } else if (sequence != s_ctx.cur_packet) {
        ESP_LOGE(TAG, "packet sequence %u, expected %u", sequence, s_ctx.cur_packet);
        send_fw_ack(sector, BLE_OTA_FW_ACK_LEN_ERR, s_ctx.cur_sector);
        return;
    }

    if ((uint32_t)s_ctx.sector_off + payload_len > BLE_OTA_SECTOR_SIZE) {
        ESP_LOGE(TAG, "sector overflow: %u + %u > %d",
                 s_ctx.sector_off, payload_len, BLE_OTA_SECTOR_SIZE);
        s_ctx.sector_off = 0;
        s_ctx.cur_packet = 0;
        send_fw_ack(sector, BLE_OTA_FW_ACK_LEN_ERR, s_ctx.cur_sector);
        return;
    }

    if (payload_len > 0) {
        memcpy(&s_ctx.sector_buf[s_ctx.sector_off], payload, payload_len);
        s_ctx.sector_off = (uint16_t)(s_ctx.sector_off + payload_len);
    }

    if (!last) {
        s_ctx.cur_packet++;
        return;
    }

    /* --- sector complete -------------------------------------------------- */

    const uint16_t calc_crc = ble_ota_crc16(s_ctx.sector_buf, s_ctx.sector_off);
    if (calc_crc != recv_crc) {
        ESP_LOGE(TAG, "sector %u CRC mismatch: got 0x%04X, want 0x%04X",
                 sector, recv_crc, calc_crc);
        s_ctx.sector_off = 0;
        s_ctx.cur_packet = 0;
        send_fw_ack(sector, BLE_OTA_FW_ACK_CRC_ERR, s_ctx.cur_sector);
        return;
    }

    esp_err_t err = esp_ota_write(s_ctx.ota_handle, s_ctx.sector_buf, s_ctx.sector_off);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_write failed: %s", esp_err_to_name(err));
        send_fw_ack(sector, BLE_OTA_FW_ACK_CRC_ERR, s_ctx.cur_sector);
        ota_abort("flash write error");
        return;
    }

    s_ctx.recv_total += s_ctx.sector_off;
    s_ctx.sector_off = 0;
    s_ctx.cur_packet = 0;
    s_ctx.cur_sector++;

    send_fw_ack(sector, BLE_OTA_FW_ACK_SUCCESS, s_ctx.cur_sector);
    update_progress();

    ESP_LOGD(TAG, "sector %u ok, %" PRIu32 "/%" PRIu32 " bytes",
             sector, s_ctx.recv_total, s_ctx.fw_len);

    if (s_ctx.recv_total >= s_ctx.fw_len) {
        ota_finish();
    }
}

static void handle_customer(const uint8_t *data, uint16_t len)
{
    /* Vendor channel: echo back so the app's "custom data" screen shows a
     * response. Replace with whatever your product needs. */
    ESP_LOGI(TAG, "customer data, %u bytes", len);
    ble_ota_tx(BLE_OTA_CH_CUSTOMER, data, len);
}

/* ------------------------------------------------------------------------ */
/* Task and queue                                                           */
/* ------------------------------------------------------------------------ */

void ble_ota_proto_enqueue(ble_ota_ch_t ch, const uint8_t *data, uint16_t len)
{
    if (s_queue == NULL || len == 0) {
        return;
    }

    ota_pkt_t pkt = { .ch = ch, .len = len, .data = malloc(len) };
    if (pkt.data == NULL) {
        ESP_LOGE(TAG, "out of memory, dropping %u-byte packet", len);
        return;
    }
    memcpy(pkt.data, data, len);

    if (xQueueSend(s_queue, &pkt, 0) != pdTRUE) {
        ESP_LOGE(TAG, "queue full, dropping %u-byte packet", len);
        free(pkt.data);
    }
}

void ble_ota_proto_on_disconnect(void)
{
    /* Only flag it here -- the OTA task owns the state machine. A completed
     * image is left alone so the pending reboot still happens. */
    if (s_ctx.running) {
        ota_pkt_t pkt = { .ch = BLE_OTA_CH_MAX, .len = 0, .data = NULL };
        if (s_queue != NULL) {
            xQueueSend(s_queue, &pkt, 0);
        }
    }
}

static void ota_task(void *arg)
{
    (void)arg;
    ota_pkt_t pkt;

    for (;;) {
        if (xQueueReceive(s_queue, &pkt, pdMS_TO_TICKS(200)) == pdTRUE) {
            if (pkt.data == NULL) {
                ota_abort("client disconnected mid-transfer");
            } else {
                switch (pkt.ch) {
                case BLE_OTA_CH_COMMAND:  handle_command(pkt.data, pkt.len);  break;
                case BLE_OTA_CH_RECV_FW:  handle_firmware(pkt.data, pkt.len); break;
                case BLE_OTA_CH_CUSTOMER: handle_customer(pkt.data, pkt.len); break;
                default: break;
                }
                free(pkt.data);
            }
        }

        if (s_ctx.reboot_at != 0 && esp_timer_get_time() >= s_ctx.reboot_at) {
            ESP_LOGI(TAG, "restarting");
            vTaskDelay(pdMS_TO_TICKS(100));
            esp_restart();
        }
    }
}

esp_err_t ble_ota_proto_start(void)
{
    ota_reset_state();

    s_queue = xQueueCreate(OTA_QUEUE_DEPTH, sizeof(ota_pkt_t));
    if (s_queue == NULL) {
        return ESP_ERR_NO_MEM;
    }

    if (xTaskCreate(ota_task, "ble_ota", OTA_TASK_STACK, NULL,
                    OTA_TASK_PRIO, NULL) != pdPASS) {
        vQueueDelete(s_queue);
        s_queue = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
