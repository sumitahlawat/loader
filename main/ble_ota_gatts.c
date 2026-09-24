/*
 * NimBLE GATT server for the Espressif BLE OTA profile (service 0x8018).
 *
 * All four characteristics are declared even though this firmware only acts on
 * two of them: the Android client refuses to enable its "Start OTA" button
 * unless it discovers 0x8020, 0x8021, 0x8022 and 0x8023, and its CCCD-write
 * chain stalls if any of them is missing.
 */

#include <inttypes.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "ble_ota.h"
#include "custom_svc.h"

static const char *TAG = "ble_ota_gatts";

/* ble_store_config_init() has no public header in ESP-IDF; forward-declare it
 * the same way the upstream bleprph example does. */
void ble_store_config_init(void);

#define DIS_SVC_UUID16              0x180A
#define DIS_CHR_FW_REVISION         0x2A26
#define DIS_CHR_MANUFACTURER        0x2A29

/* Bounded wait for an outstanding indication to be confirmed before we give up
 * on a transmit. 50 * 10 ms comfortably outlives one connection interval. */
#define OTA_TX_RETRY_COUNT          50
#define OTA_TX_RETRY_DELAY_MS       10

static uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_val_handle[BLE_OTA_CH_MAX];
static bool     s_sub_indicate[BLE_OTA_CH_MAX];
static bool     s_sub_notify[BLE_OTA_CH_MAX];
static uint8_t  s_own_addr_type;

/*
 * Advertising window. The device is discoverable for
 * CONFIG_BLE_OTA_ADV_WINDOW_MS after power-on and then goes quiet, so the radio
 * is only exposed during a start-up update window.
 *
 * s_window_open is the timed window itself. s_window_forced is a separate latch
 * for the two cases that must outlive it: an update that was interrupted
 * mid-transfer, and an explicit ble_ota_adv_reopen() from the application.
 * Keeping them apart means the recovery path cannot be silently cancelled by
 * the boot timer firing a moment later.
 */
static bool               s_window_open = true;
static bool               s_window_forced;
static esp_timer_handle_t s_window_timer;

static int  gatt_ota_access(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg);
static int  gatt_dis_access(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg);
static int  ble_ota_gap_event(struct ble_gap_event *event, void *arg);
static void ble_ota_advertise(void);

/* ------------------------------------------------------------------------ */
/* GATT attribute table                                                     */
/* ------------------------------------------------------------------------ */

static const ble_uuid16_t s_uuid_ota_svc      = BLE_UUID16_INIT(BLE_OTA_SVC_UUID16);
static const ble_uuid16_t s_uuid_recv_fw      = BLE_UUID16_INIT(BLE_OTA_CHR_RECV_FW);
static const ble_uuid16_t s_uuid_progress     = BLE_UUID16_INIT(BLE_OTA_CHR_PROGRESS_BAR);
static const ble_uuid16_t s_uuid_command      = BLE_UUID16_INIT(BLE_OTA_CHR_COMMAND);
static const ble_uuid16_t s_uuid_customer     = BLE_UUID16_INIT(BLE_OTA_CHR_CUSTOMER);

static const ble_uuid16_t s_uuid_dis_svc      = BLE_UUID16_INIT(DIS_SVC_UUID16);
static const ble_uuid16_t s_uuid_dis_fw_rev   = BLE_UUID16_INIT(DIS_CHR_FW_REVISION);
static const ble_uuid16_t s_uuid_dis_manuf    = BLE_UUID16_INIT(DIS_CHR_MANUFACTURER);

/* The client writes ENABLE_INDICATION_VALUE to every CCCD, so INDICATE must be
 * present. NOTIFY is declared too so other tools can use the cheaper path. */
#define OTA_WRITE_FLAGS (BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP | \
                         BLE_GATT_CHR_F_NOTIFY | BLE_GATT_CHR_F_INDICATE)

static const struct ble_gatt_svc_def s_gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_uuid_ota_svc.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid       = &s_uuid_recv_fw.u,
                .access_cb  = gatt_ota_access,
                .flags      = OTA_WRITE_FLAGS,
                .val_handle = &s_val_handle[BLE_OTA_CH_RECV_FW],
            },
            {
                .uuid       = &s_uuid_progress.u,
                .access_cb  = gatt_ota_access,
                .flags      = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY |
                              BLE_GATT_CHR_F_INDICATE,
                .val_handle = &s_val_handle[BLE_OTA_CH_PROGRESS],
            },
            {
                .uuid       = &s_uuid_command.u,
                .access_cb  = gatt_ota_access,
                .flags      = OTA_WRITE_FLAGS,
                .val_handle = &s_val_handle[BLE_OTA_CH_COMMAND],
            },
            {
                .uuid       = &s_uuid_customer.u,
                .access_cb  = gatt_ota_access,
                .flags      = OTA_WRITE_FLAGS,
                .val_handle = &s_val_handle[BLE_OTA_CH_CUSTOMER],
            },
            { 0 },
        },
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_uuid_dis_svc.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid      = &s_uuid_dis_fw_rev.u,
                .access_cb = gatt_dis_access,
                .flags     = BLE_GATT_CHR_F_READ,
            },
            {
                .uuid      = &s_uuid_dis_manuf.u,
                .access_cb = gatt_dis_access,
                .flags     = BLE_GATT_CHR_F_READ,
            },
            { 0 },
        },
    },
    { 0 },
};

/* ------------------------------------------------------------------------ */
/* Access callbacks                                                         */
/* ------------------------------------------------------------------------ */

static int gatt_ota_access(uint16_t conn_handle, uint16_t attr_handle,
                           struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    const uint16_t uuid = ble_uuid_u16(ctxt->chr->uuid);

    switch (ctxt->op) {
    case BLE_GATT_ACCESS_OP_WRITE_CHR: {
        uint8_t  buf[BLE_OTA_ATT_MAX_LEN];
        uint16_t out_len = 0;

        int rc = ble_hs_mbuf_to_flat(ctxt->om, buf, sizeof(buf), &out_len);
        if (rc != 0) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }

        switch (uuid) {
        case BLE_OTA_CHR_RECV_FW:
            ble_ota_proto_enqueue(BLE_OTA_CH_RECV_FW, buf, out_len);
            break;
        case BLE_OTA_CHR_COMMAND:
            ble_ota_proto_enqueue(BLE_OTA_CH_COMMAND, buf, out_len);
            break;
        case BLE_OTA_CHR_CUSTOMER:
            ble_ota_proto_enqueue(BLE_OTA_CH_CUSTOMER, buf, out_len);
            break;
        default:
            return BLE_ATT_ERR_UNLIKELY;
        }
        return 0;
    }

    case BLE_GATT_ACCESS_OP_READ_CHR: {
        if (uuid != BLE_OTA_CHR_PROGRESS_BAR) {
            return BLE_ATT_ERR_READ_NOT_PERMITTED;
        }
        uint8_t progress[2];
        ble_ota_proto_get_progress(progress);
        int rc = os_mbuf_append(ctxt->om, progress, sizeof(progress));
        return (rc == 0) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }

    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
}

static int gatt_dis_access(uint16_t conn_handle, uint16_t attr_handle,
                           struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }

    const char *value;
    switch (ble_uuid_u16(ctxt->chr->uuid)) {
    case DIS_CHR_FW_REVISION:  value = CONFIG_BLE_OTA_FW_REVISION; break;
    case DIS_CHR_MANUFACTURER: value = "Espressif";                break;
    default:                   return BLE_ATT_ERR_UNLIKELY;
    }

    int rc = os_mbuf_append(ctxt->om, value, strlen(value));
    return (rc == 0) ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* ------------------------------------------------------------------------ */
/* Transmit helper                                                          */
/* ------------------------------------------------------------------------ */

static int ota_tx_once(ble_ota_ch_t ch, const uint8_t *data, uint16_t len)
{
    const uint16_t conn = s_conn_handle;
    if (conn == BLE_HS_CONN_HANDLE_NONE) {
        return BLE_HS_ENOTCONN;
    }

    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
    if (om == NULL) {
        return BLE_HS_ENOMEM;
    }

    /* Both calls consume the mbuf, including on failure. */
    if (s_sub_indicate[ch]) {
        return ble_gatts_indicate_custom(conn, s_val_handle[ch], om);
    }
    return ble_gatts_notify_custom(conn, s_val_handle[ch], om);
}

int ble_ota_tx(ble_ota_ch_t ch, const uint8_t *data, uint16_t len)
{
    if (ch >= BLE_OTA_CH_MAX) {
        return BLE_HS_EINVAL;
    }
    if (!s_sub_indicate[ch] && !s_sub_notify[ch]) {
        /* Client has not subscribed yet -- dropping is correct, not an error. */
        return 0;
    }

    for (int i = 0; i < OTA_TX_RETRY_COUNT; i++) {
        int rc = ota_tx_once(ch, data, len);
        if (rc != BLE_HS_EBUSY) {
            if (rc != 0) {
                ESP_LOGW(TAG, "tx on ch%d failed, rc=%d", (int)ch, rc);
            }
            return rc;
        }
        /* An earlier indication is still awaiting its confirmation. */
        vTaskDelay(pdMS_TO_TICKS(OTA_TX_RETRY_DELAY_MS));
    }

    ESP_LOGE(TAG, "tx on ch%d timed out waiting for indication confirm", (int)ch);
    return BLE_HS_EBUSY;
}

bool ble_ota_is_connected(void)
{
    return s_conn_handle != BLE_HS_CONN_HANDLE_NONE;
}

/* ------------------------------------------------------------------------ */
/* GAP                                                                      */
/* ------------------------------------------------------------------------ */

static void ble_ota_advertise(void)
{
    if (!s_window_open && !s_window_forced) {
        return;
    }

    struct ble_hs_adv_fields fields;
    memset(&fields, 0, sizeof(fields));

    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;

    fields.tx_pwr_lvl_is_present = 1;
    fields.tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO;

    /* Advertise 0x8018 so UUID-filtering scanners find us. */
    static ble_uuid16_t adv_uuid = BLE_UUID16_INIT(BLE_OTA_SVC_UUID16);
    fields.uuids16 = &adv_uuid;
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;

    const char *name = CONFIG_BLE_OTA_DEVICE_NAME;
    fields.name = (uint8_t *)name;
    fields.name_len = (uint8_t)strlen(name);
    fields.name_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_adv_set_fields rc=%d", rc);
        return;
    }

    /* The 128-bit custom service UUID is 18 bytes of AD and will not fit
     * alongside the name in the 31-byte advertisement, so it goes in the scan
     * response. The OTA app finds us from the primary advertisement either way. */
    struct ble_hs_adv_fields rsp_fields;
    memset(&rsp_fields, 0, sizeof(rsp_fields));
    rsp_fields.uuids128 = (ble_uuid128_t *)custom_svc_uuid();
    rsp_fields.num_uuids128 = 1;
    rsp_fields.uuids128_is_complete = 1;

    rc = ble_gap_adv_rsp_set_fields(&rsp_fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_adv_rsp_set_fields rc=%d", rc);
        return;
    }

    struct ble_gap_adv_params adv_params;
    memset(&adv_params, 0, sizeof(adv_params));
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER,
                           &adv_params, ble_ota_gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gap_adv_start rc=%d", rc);
        return;
    }
    ESP_LOGI(TAG, "advertising as \"%s\" (service 0x%04X)", name, BLE_OTA_SVC_UUID16);
}

/* ------------------------------------------------------------------------ */
/* Advertising window                                                       */
/* ------------------------------------------------------------------------ */

static void window_stop_advertising(const char *reason)
{
    /* Only stops the beacon. A connection already up -- and an OTA running over
     * it -- is deliberately left alone. */
    int rc = ble_gap_adv_stop();
    if (rc == 0) {
        ESP_LOGI(TAG, "advertising stopped (%s)", reason);
    } else if (rc != BLE_HS_EALREADY && rc != BLE_HS_EDISABLED) {
        ESP_LOGW(TAG, "ble_gap_adv_stop rc=%d", rc);
    }
}

/* Runs on the esp_timer task; NimBLE host calls are safe from there. */
static void window_expired_cb(void *arg)
{
    (void)arg;
    s_window_open = false;

    if (s_window_forced) {
        return;
    }
    if (s_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        /* Already connected, so the beacon is off anyway. */
        ESP_LOGI(TAG, "advertising window closed while connected");
        return;
    }
    window_stop_advertising("window closed");
}

static esp_err_t window_arm(uint32_t window_ms, bool from_boot)
{
    if (s_window_timer == NULL) {
        const esp_timer_create_args_t args = {
            .callback = window_expired_cb,
            .name     = "ble_adv_window",
        };
        esp_err_t err = esp_timer_create(&args, &s_window_timer);
        if (err != ESP_OK) {
            return err;
        }
    }

    esp_timer_stop(s_window_timer);     /* fine if it was never started */

    if (window_ms == 0) {
        ESP_LOGI(TAG, "advertising window disabled -- advertising indefinitely");
        s_window_open = true;
        return ESP_OK;
    }

    int64_t remaining_us = (int64_t)window_ms * 1000;
    if (from_boot) {
        /* esp_timer's clock starts at power-on, so subtracting the time
         * already spent booting makes the window genuinely "since power-on"
         * rather than "since BLE came up". */
        remaining_us -= esp_timer_get_time();
    }

    if (remaining_us <= 0) {
        s_window_open = false;
        ESP_LOGW(TAG, "advertising window of %" PRIu32 " ms already elapsed at boot",
                 window_ms);
        return ESP_OK;
    }

    s_window_open = true;
    ESP_LOGI(TAG, "advertising for %" PRId64 " ms", remaining_us / 1000);
    return esp_timer_start_once(s_window_timer, remaining_us);
}

bool ble_ota_adv_active(void)
{
    return ble_gap_adv_active() != 0;
}

esp_err_t ble_ota_adv_reopen(uint32_t window_ms)
{
    s_window_forced = (window_ms == 0);

    esp_err_t err = window_arm(window_ms, false);
    if (err != ESP_OK) {
        return err;
    }
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        ble_ota_advertise();
    }
    return ESP_OK;
}

esp_err_t ble_ota_adv_close(void)
{
    s_window_open = false;
    s_window_forced = false;
    if (s_window_timer != NULL) {
        esp_timer_stop(s_window_timer);
    }
    window_stop_advertising("closed by application");
    return ESP_OK;
}

static void ble_ota_clear_subscriptions(void)
{
    for (int i = 0; i < BLE_OTA_CH_MAX; i++) {
        s_sub_indicate[i] = false;
        s_sub_notify[i] = false;
    }
}

static int ble_ota_gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;

    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_conn_handle = event->connect.conn_handle;
            ble_ota_clear_subscriptions();
            custom_svc_on_connect(s_conn_handle);
            ESP_LOGI(TAG, "connected, handle=%d", s_conn_handle);
            /* Ask for a fast interval; the client drives the MTU exchange. */
            struct ble_gap_upd_params params = {
                .itvl_min = 6,      /* 7.5 ms  */
                .itvl_max = 12,     /* 15 ms   */
                .latency  = 0,
                .supervision_timeout = 400, /* 4 s */
            };
            ble_gap_update_params(s_conn_handle, &params);
        } else {
            ESP_LOGW(TAG, "connect failed, status=%d", event->connect.status);
            ble_ota_advertise();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "disconnected, reason=%d", event->disconnect.reason);
        s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        ble_ota_clear_subscriptions();
        custom_svc_on_disconnect();

        /* Check before ble_ota_proto_on_disconnect(): that only queues the
         * abort, so the flag is still true here. If the link dropped with an
         * image half-written, reopen advertising even though the window has
         * closed -- otherwise a dropped connection leaves a partially
         * programmed board needing a power cycle to retry. */
        if (!s_window_open && !s_window_forced && ble_ota_proto_transfer_active()) {
            ESP_LOGW(TAG, "link lost mid-update -- reopening advertising for a retry");
            s_window_forced = true;
        }

        ble_ota_proto_on_disconnect();
        ble_ota_advertise();
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        ble_ota_advertise();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE: {
        for (int i = 0; i < BLE_OTA_CH_MAX; i++) {
            if (event->subscribe.attr_handle == s_val_handle[i]) {
                s_sub_indicate[i] = event->subscribe.cur_indicate;
                s_sub_notify[i] = event->subscribe.cur_notify;
                ESP_LOGI(TAG, "subscribe ch%d notify=%d indicate=%d",
                         i, s_sub_notify[i], s_sub_indicate[i]);
                return 0;
            }
        }
        custom_svc_on_subscribe(event->subscribe.attr_handle,
                                event->subscribe.cur_notify,
                                event->subscribe.cur_indicate);
        return 0;
    }

    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(TAG, "MTU negotiated: %d (max fw payload %d bytes)",
                 event->mtu.value, event->mtu.value - 3 - BLE_OTA_FW_HDR_LEN);
        if (event->mtu.value < 466) {
            ESP_LOGW(TAG, "MTU below 466 -- the Espressif OTA app still sends "
                          "463-byte packets and the transfer will fail. Raise "
                          "CONFIG_BT_NIMBLE_ATT_PREFERRED_MTU.");
        }
        return 0;

    case BLE_GAP_EVENT_CONN_UPDATE:
    case BLE_GAP_EVENT_NOTIFY_TX:
        return 0;

    case BLE_GAP_EVENT_REPEAT_PAIRING: {
        struct ble_gap_conn_desc desc;
        if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) != 0) {
            return BLE_GAP_REPEAT_PAIRING_IGNORE;
        }
        ble_store_util_delete_peer(&desc.peer_id_addr);
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }

    default:
        return 0;
    }
}

/* ------------------------------------------------------------------------ */
/* Host bring-up                                                            */
/* ------------------------------------------------------------------------ */

static void ble_ota_on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_hs_util_ensure_addr rc=%d", rc);
        return;
    }
    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_hs_id_infer_auto rc=%d", rc);
        return;
    }

    /* Armed here rather than in ble_ota_gatts_start() because a host reset
     * re-runs the sync callback, and the window should be re-evaluated against
     * the same power-on deadline rather than restarted from scratch. */
    esp_err_t err = window_arm(CONFIG_BLE_OTA_ADV_WINDOW_MS, true);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "advertising window timer failed: %s -- advertising anyway",
                 esp_err_to_name(err));
        s_window_open = true;
    }

    ble_ota_advertise();
}

static void ble_ota_on_reset(int reason)
{
    ESP_LOGE(TAG, "NimBLE host reset, reason=%d", reason);
    s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    ble_ota_clear_subscriptions();
}

static void ble_ota_host_task(void *param)
{
    (void)param;
    nimble_port_run();          /* returns only after nimble_port_stop() */
    nimble_port_freertos_deinit();
}

esp_err_t ble_ota_gatts_start(void)
{
    for (int i = 0; i < BLE_OTA_CH_MAX; i++) {
        s_val_handle[i] = 0;
    }

    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed: %s", esp_err_to_name(err));
        return err;
    }

    ble_hs_cfg.reset_cb          = ble_ota_on_reset;
    ble_hs_cfg.sync_cb           = ble_ota_on_sync;
    ble_hs_cfg.store_status_cb   = ble_store_util_status_rr;
    ble_hs_cfg.sm_io_cap         = BLE_HS_IO_NO_INPUT_OUTPUT;

#ifdef CONFIG_BT_NIMBLE_GAP_SERVICE
    ble_svc_gap_init();
#endif
    ble_svc_gatt_init();

    int rc = ble_gatts_count_cfg(s_gatt_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_count_cfg rc=%d", rc);
        return ESP_FAIL;
    }
    rc = ble_gatts_add_svcs(s_gatt_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_add_svcs rc=%d", rc);
        return ESP_FAIL;
    }

    /* NimBLE accepts several count_cfg/add_svcs rounds before the server
     * starts, so the custom service registers its own attributes. */
    esp_err_t cerr = custom_svc_init();
    if (cerr != ESP_OK) {
        ESP_LOGE(TAG, "custom_svc_init failed: %s", esp_err_to_name(cerr));
        return cerr;
    }

#ifdef CONFIG_BT_NIMBLE_GAP_SERVICE
    rc = ble_svc_gap_device_name_set(CONFIG_BLE_OTA_DEVICE_NAME);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_svc_gap_device_name_set rc=%d", rc);
        return ESP_FAIL;
    }
#endif

    ble_store_config_init();
    nimble_port_freertos_init(ble_ota_host_task);
    return ESP_OK;
}
