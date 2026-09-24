/*
 * Custom application service (see custom_svc.h for the UUID map).
 *
 * Registered as its own GATT service: NimBLE allows ble_gatts_count_cfg() /
 * ble_gatts_add_svcs() to be called several times before the server starts, so
 * this file owns its attributes end to end and ble_ota_gatts.c only has to
 * forward link events.
 */

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "sdkconfig.h"

#include "host/ble_hs.h"

#include "custom_svc.h"

static const char *TAG = "custom_svc";

#define NOTIFY_TASK_STACK   3072
#define NOTIFY_TASK_PRIO    4

/*
 * BLE_UUID128_INIT takes the bytes little-endian, i.e. reversed relative to the
 * printed form. Base UUID: 5f6d00xx-9b3d-4c1e-8a77-2e1c7f4d9b60
 */
#define CUSTOM_UUID128(b12, b13)                                        \
    BLE_UUID128_INIT(0x60, 0x9b, 0x4d, 0x7f, 0x1c, 0x2e, 0x77, 0x8a,    \
                     0x1e, 0x4c, 0x3d, 0x9b, (b12), (b13), 0x6d, 0x5f)

static const ble_uuid128_t s_uuid_svc     = CUSTOM_UUID128(0x01, 0x00);
static const ble_uuid128_t s_uuid_version = CUSTOM_UUID128(0x02, 0x00);
static const ble_uuid128_t s_uuid_control = CUSTOM_UUID128(0x03, 0x00);
static const ble_uuid128_t s_uuid_status  = CUSTOM_UUID128(0x04, 0x00);

static const ble_uuid16_t s_uuid_cud = BLE_UUID16_INIT(0x2901);

/* ------------------------------------------------------------------ state */

static SemaphoreHandle_t s_lock;

static uint8_t  s_version[CUSTOM_SVC_VERSION_LEN] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x01 };
static uint8_t  s_last_write[CUSTOM_SVC_WRITE_MAX_LEN];
static uint16_t s_last_write_len;

static uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_status_val_handle;
static uint16_t s_version_val_handle;
static uint16_t s_control_val_handle;
static bool     s_status_subscribed;
static uint32_t s_counter;

/* ------------------------------------------------------------- callbacks */

static int chr_access(uint16_t conn_handle, uint16_t attr_handle,
                      struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)arg;

    switch (ctxt->op) {
    case BLE_GATT_ACCESS_OP_READ_CHR: {
        if (attr_handle != s_version_val_handle) {
            return BLE_ATT_ERR_READ_NOT_PERMITTED;
        }
        uint8_t version[CUSTOM_SVC_VERSION_LEN];
        custom_svc_get_version(version);
        int rc = os_mbuf_append(ctxt->om, version, sizeof(version));
        return (rc == 0) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }

    case BLE_GATT_ACCESS_OP_WRITE_CHR: {
        if (attr_handle != s_control_val_handle) {
            return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
        }

        uint8_t  buf[CUSTOM_SVC_WRITE_MAX_LEN];
        uint16_t len = 0;
        if (ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &len) != 0) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }

        xSemaphoreTake(s_lock, portMAX_DELAY);
        memcpy(s_last_write, buf, len);
        s_last_write_len = len;
        xSemaphoreGive(s_lock);

        ESP_LOG_BUFFER_HEX_LEVEL(TAG, buf, len, ESP_LOG_INFO);
        return 0;
    }

    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
}

/* 0x2901 Characteristic User Description; the label comes in through arg. */
static int dsc_access(uint16_t conn_handle, uint16_t attr_handle,
                      struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_DSC) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    const char *label = (const char *)arg;
    int rc = os_mbuf_append(ctxt->om, label, strlen(label));
    return (rc == 0) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* --------------------------------------------------------- attribute table */

static const struct ble_gatt_svc_def s_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_uuid_svc.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid       = &s_uuid_version.u,
                .access_cb  = chr_access,
                .flags      = BLE_GATT_CHR_F_READ,
                .val_handle = &s_version_val_handle,
                .descriptors = (struct ble_gatt_dsc_def[]) {
                    {
                        .uuid      = &s_uuid_cud.u,
                        .att_flags = BLE_ATT_F_READ,
                        .access_cb = dsc_access,
                        .arg       = (void *)"Version",
                    },
                    { 0 },
                },
            },
            {
                .uuid       = &s_uuid_control.u,
                .access_cb  = chr_access,
                .flags      = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
                .val_handle = &s_control_val_handle,
                .descriptors = (struct ble_gatt_dsc_def[]) {
                    {
                        .uuid      = &s_uuid_cud.u,
                        .att_flags = BLE_ATT_F_READ,
                        .access_cb = dsc_access,
                        .arg       = (void *)"Control",
                    },
                    { 0 },
                },
            },
            {
                .uuid       = &s_uuid_status.u,
                .access_cb  = chr_access,
                .flags      = BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_status_val_handle,
                .descriptors = (struct ble_gatt_dsc_def[]) {
                    {
                        .uuid      = &s_uuid_cud.u,
                        .att_flags = BLE_ATT_F_READ,
                        .access_cb = dsc_access,
                        .arg       = (void *)"Status",
                    },
                    { 0 },
                },
            },
            { 0 },
        },
    },
    { 0 },
};

/* ------------------------------------------------------------- public API */

const ble_uuid128_t *custom_svc_uuid(void)
{
    return &s_uuid_svc;
}

void custom_svc_set_version(const uint8_t version[CUSTOM_SVC_VERSION_LEN])
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(s_version, version, CUSTOM_SVC_VERSION_LEN);
    xSemaphoreGive(s_lock);
}

void custom_svc_get_version(uint8_t out[CUSTOM_SVC_VERSION_LEN])
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(out, s_version, CUSTOM_SVC_VERSION_LEN);
    xSemaphoreGive(s_lock);
}

uint16_t custom_svc_get_last_write(uint8_t *out, uint16_t out_size)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint16_t n = s_last_write_len < out_size ? s_last_write_len : out_size;
    memcpy(out, s_last_write, n);
    xSemaphoreGive(s_lock);
    return n;
}

int custom_svc_notify(const uint8_t *data, uint16_t len)
{
    const uint16_t conn = s_conn_handle;
    if (conn == BLE_HS_CONN_HANDLE_NONE || !s_status_subscribed) {
        return 0;
    }

    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
    if (om == NULL) {
        return BLE_HS_ENOMEM;
    }
    return ble_gatts_notify_custom(conn, s_status_val_handle, om);
}

void custom_svc_on_connect(uint16_t conn_handle)
{
    s_conn_handle = conn_handle;
    s_status_subscribed = false;
    s_counter = 0;
}

void custom_svc_on_disconnect(void)
{
    s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    s_status_subscribed = false;
    s_counter = 0;
}

bool custom_svc_on_subscribe(uint16_t attr_handle, bool notify, bool indicate)
{
    (void)indicate;
    if (attr_handle != s_status_val_handle) {
        return false;
    }
    s_status_subscribed = notify;
    ESP_LOGI(TAG, "status notifications %s", notify ? "enabled" : "disabled");
    return true;
}

/* ---------------------------------------------------------- notify source */

static void notify_task(void *arg)
{
    (void)arg;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(CONFIG_CUSTOM_SVC_NOTIFY_PERIOD_MS));

        if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || !s_status_subscribed) {
            continue;
        }

        const uint32_t value = ++s_counter;
        const uint8_t payload[4] = {
            (uint8_t)(value & 0xFF),
            (uint8_t)((value >> 8) & 0xFF),
            (uint8_t)((value >> 16) & 0xFF),
            (uint8_t)((value >> 24) & 0xFF),
        };
        custom_svc_notify(payload, sizeof(payload));
    }
}

esp_err_t custom_svc_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }

    int rc = ble_gatts_count_cfg(s_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_count_cfg rc=%d", rc);
        return ESP_FAIL;
    }
    rc = ble_gatts_add_svcs(s_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_add_svcs rc=%d", rc);
        return ESP_FAIL;
    }

    if (xTaskCreate(notify_task, "custom_ntf", NOTIFY_TASK_STACK, NULL,
                    NOTIFY_TASK_PRIO, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "registered, version %02x%02x%02x%02x%02x%02x",
             s_version[0], s_version[1], s_version[2],
             s_version[3], s_version[4], s_version[5]);
    return ESP_OK;
}
