/*
 * Host-side test for ble_ota_proto.c.
 *
 * Compiles the real protocol engine against tiny stubs for FreeRTOS and the
 * ESP-IDF OTA API, then drives it with a client that frames packets exactly the
 * way EspressifApps/esp-ble-ota-android does (4096-byte sectors, 463-byte
 * packets, 0xFF terminator carrying a trailing CRC-16). Checks that the
 * reassembled image is byte-identical to what was sent and that the ACK stream
 * matches what the app expects.
 *
 * Build and run:
 *   cc -I. -Istub -o host_test host_test.c ../main/ble_ota_proto.c && ./host_test
 */

#include <assert.h>
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ble_ota.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"

/* ---------------------------------------------------------------- stubs -- */

#define MAX_IMAGE      (256 * 1024)
#define QUEUE_CAP      256

static uint8_t  g_flash[MAX_IMAGE];
static size_t   g_flash_len;
static bool     g_ota_open;
static bool     g_boot_set;
static int64_t  g_now_us;
static bool     g_rebooted;

static const esp_partition_t g_part = { .address = 0x190000, .size = 0x180000, .label = "ota_1" };

const char *esp_err_to_name(esp_err_t e) { (void)e; return "ERR"; }

const esp_partition_t *esp_ota_get_next_update_partition(const esp_partition_t *p)
{ (void)p; return &g_part; }

esp_err_t esp_ota_begin(const esp_partition_t *p, size_t sz, esp_ota_handle_t *h)
{ (void)p; (void)sz; g_ota_open = true; g_flash_len = 0; *h = 1; return ESP_OK; }

esp_err_t esp_ota_write(esp_ota_handle_t h, const void *d, size_t n)
{
    (void)h;
    assert(g_ota_open);
    assert(g_flash_len + n <= MAX_IMAGE);
    memcpy(g_flash + g_flash_len, d, n);
    g_flash_len += n;
    return ESP_OK;
}

esp_err_t esp_ota_end(esp_ota_handle_t h)   { (void)h; g_ota_open = false; return ESP_OK; }
esp_err_t esp_ota_abort(esp_ota_handle_t h) { (void)h; g_ota_open = false; return ESP_OK; }
esp_err_t esp_ota_set_boot_partition(const esp_partition_t *p)
{ (void)p; g_boot_set = true; return ESP_OK; }

int64_t esp_timer_get_time(void) { return g_now_us; }

/* --- cooperative "scheduler": the OTA task runs on the main thread and jumps
 *     back out whenever its queue runs dry or it decides to reboot. --------- */

static jmp_buf     g_pump_jb;
static void      (*g_task_fn)(void *);

static struct { void *items; unsigned cap, sz, head, tail, count; } g_q;

void *xQueueCreate(unsigned n, unsigned sz)
{
    g_q.items = calloc(n, sz);
    g_q.cap = n; g_q.sz = sz; g_q.head = g_q.tail = g_q.count = 0;
    return &g_q;
}
void vQueueDelete(void *q) { (void)q; free(g_q.items); }

int xQueueSend(void *q, const void *item, uint32_t w)
{
    (void)q; (void)w;
    if (g_q.count == g_q.cap) return 0;
    memcpy((char *)g_q.items + (size_t)g_q.tail * g_q.sz, item, g_q.sz);
    g_q.tail = (g_q.tail + 1) % g_q.cap;
    g_q.count++;
    return 1;
}

/*
 * Empty queue returns a timeout, exactly like the real xQueueReceive() with a
 * 200 ms wait, so the task still runs its post-timeout reboot check. After a
 * couple of idle rounds there is nothing more to do, so yield to the caller.
 */
static int g_idle_rounds;

int xQueueReceive(void *q, void *item, uint32_t w)
{
    (void)q;
    if (g_q.count == 0) {
        g_now_us += (int64_t)w * 1000;
        if (++g_idle_rounds >= 2) {
            longjmp(g_pump_jb, 1);
        }
        return 0;
    }
    g_idle_rounds = 0;
    memcpy(item, (char *)g_q.items + (size_t)g_q.head * g_q.sz, g_q.sz);
    g_q.head = (g_q.head + 1) % g_q.cap;
    g_q.count--;
    return 1;
}

int xTaskCreate(void (*fn)(void *), const char *n, uint32_t s, void *p, uint32_t pr, void *h)
{ (void)n; (void)s; (void)p; (void)pr; (void)h; g_task_fn = fn; return 1; }

void vTaskDelay(uint32_t t) { g_now_us += (int64_t)t * 1000; }
void esp_restart(void) { g_rebooted = true; longjmp(g_pump_jb, 2); }

static void pump(void)
{
    g_idle_rounds = 0;
    if (setjmp(g_pump_jb) == 0) {
        g_task_fn(NULL);
    }
}

/* --- captured transmissions ---------------------------------------------- */

typedef struct { ble_ota_ch_t ch; uint16_t len; uint8_t data[64]; } tx_rec_t;
static tx_rec_t g_tx[4096];
static int      g_tx_n;

int ble_ota_tx(ble_ota_ch_t ch, const uint8_t *data, uint16_t len)
{
    assert(g_tx_n < (int)(sizeof(g_tx) / sizeof(g_tx[0])));
    tx_rec_t *r = &g_tx[g_tx_n++];
    r->ch = ch;
    r->len = len > sizeof(r->data) ? sizeof(r->data) : len;
    memcpy(r->data, data, r->len);
    return 0;
}

static tx_rec_t *last_tx_on(ble_ota_ch_t ch)
{
    for (int i = g_tx_n - 1; i >= 0; i--) {
        if (g_tx[i].ch == ch) return &g_tx[i];
    }
    return NULL;
}

/* ------------------------------------------------------------- helpers --- */

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static void     wr16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }

static int g_fail;
#define CHECK(cond, ...) do {                                 \
        if (!(cond)) { printf("  FAIL: "); printf(__VA_ARGS__); \
                       printf("\n"); g_fail++; }               \
    } while (0)

static void send_cmd(uint16_t id, uint32_t fw_len)
{
    uint8_t pkt[20] = { 0 };
    wr16(&pkt[0], id);
    if (id == BLE_OTA_CMD_START) {
        pkt[2] = fw_len & 0xFF;
        pkt[3] = (fw_len >> 8) & 0xFF;
        pkt[4] = (fw_len >> 16) & 0xFF;
        pkt[5] = (fw_len >> 24) & 0xFF;
    }
    wr16(&pkt[18], ble_ota_crc16(pkt, 18));
    ble_ota_proto_enqueue(BLE_OTA_CH_COMMAND, pkt, sizeof(pkt));
    pump();
}

/* ------------------------------------------------------------- tests ----- */

static void test_crc_vector(void)
{
    printf("crc16 check vector\n");
    uint16_t c = ble_ota_crc16((const uint8_t *)"123456789", 9);
    CHECK(c == 0x31C3, "CRC-16/XMODEM(\"123456789\") = 0x%04X, expected 0x31C3", c);
}

/*
 * Mirrors BleOTAClient.kt::initPackets() + postBinData().
 * Returns the number of sectors transferred.
 */
static int transfer(const uint8_t *bin, size_t bin_len, int packet_size)
{
    const int block = packet_size - 3;
    int sector_idx = 0;
    int expect_ack = 0;

    for (size_t off = 0; off < bin_len; off += BLE_OTA_SECTOR_SIZE, sector_idx++) {
        size_t sec_len = bin_len - off;
        if (sec_len > BLE_OTA_SECTOR_SIZE) sec_len = BLE_OTA_SECTOR_SIZE;
        const uint8_t *sector = bin + off;
        const uint16_t sec_crc = ble_ota_crc16(sector, (uint16_t)sec_len);

        int seq = 0;
        for (size_t p = 0; p < sec_len; p += block) {
            size_t n = sec_len - p;
            bool last = false;
            if (n > (size_t)block) { n = (size_t)block; } else { last = true; }

            uint8_t pkt[600];
            wr16(&pkt[0], (uint16_t)sector_idx);
            pkt[2] = last ? 0xFF : (uint8_t)seq;
            memcpy(&pkt[3], sector + p, n);
            uint16_t len = (uint16_t)(3 + n);
            if (last) { wr16(&pkt[len], sec_crc); len += 2; }
            seq++;

            ble_ota_proto_enqueue(BLE_OTA_CH_RECV_FW, pkt, len);
            pump();
        }

        /* The app blocks here until the sector ACK arrives. */
        tx_rec_t *ack = last_tx_on(BLE_OTA_CH_RECV_FW);
        CHECK(ack != NULL, "no ACK for sector %d", sector_idx);
        if (!ack) return sector_idx;
        CHECK(ack->len == 20, "sector %d ACK length %u, expected 20", sector_idx, ack->len);
        CHECK(rd16(&ack->data[0]) == (uint16_t)expect_ack,
              "sector %d ACK index %u, client expected %d",
              sector_idx, rd16(&ack->data[0]), expect_ack);
        CHECK(rd16(&ack->data[2]) == BLE_OTA_FW_ACK_SUCCESS,
              "sector %d ACK status 0x%04X", sector_idx, rd16(&ack->data[2]));
        CHECK(rd16(&ack->data[4]) == (uint16_t)(sector_idx + 1),
              "sector %d ACK next-index %u, expected %d",
              sector_idx, rd16(&ack->data[4]), sector_idx + 1);
        CHECK(rd16(&ack->data[18]) == ble_ota_crc16(ack->data, 18),
              "sector %d ACK CRC bad", sector_idx);
        expect_ack++;
    }
    return sector_idx;
}

static void reset_world(void)
{
    g_tx_n = 0;
    g_flash_len = 0;
    g_ota_open = false;
    g_boot_set = false;
    g_rebooted = false;
    g_now_us = 0;
    g_q.head = g_q.tail = g_q.count = 0;
}

static void test_full_transfer(size_t bin_len, int packet_size)
{
    printf("full transfer: %zu bytes, %d-byte packets\n", bin_len, packet_size);
    reset_world();

    uint8_t *bin = malloc(bin_len);
    for (size_t i = 0; i < bin_len; i++) {
        bin[i] = (uint8_t)((i * 31u + (i >> 8) * 7u) & 0xFF);
    }

    send_cmd(BLE_OTA_CMD_START, (uint32_t)bin_len);
    tx_rec_t *ack = last_tx_on(BLE_OTA_CH_COMMAND);
    CHECK(ack && ack->len == 20, "no START ACK");
    CHECK(ack && rd16(&ack->data[0]) == BLE_OTA_CMD_ACK, "START ACK id wrong");
    CHECK(ack && rd16(&ack->data[2]) == BLE_OTA_CMD_START, "START ACK echo wrong");
    CHECK(ack && rd16(&ack->data[4]) == BLE_OTA_CMD_ACK_ACCEPT, "START not accepted");
    CHECK(ack && rd16(&ack->data[18]) == ble_ota_crc16(ack->data, 18), "START ACK CRC bad");

    int sectors = transfer(bin, bin_len, packet_size);
    CHECK(sectors == (int)((bin_len + 4095) / 4096), "sector count %d", sectors);

    CHECK(g_flash_len == bin_len, "flashed %zu bytes, sent %zu", g_flash_len, bin_len);
    CHECK(memcmp(g_flash, bin, bin_len) == 0, "flashed image differs from source");
    CHECK(!g_ota_open, "esp_ota_end() was not called");
    CHECK(g_boot_set, "boot partition was not set");

    uint8_t prog[2];
    ble_ota_proto_get_progress(prog);
    CHECK(prog[0] == 100 && prog[1] == 0, "progress %u.%02u, expected 100.00", prog[0], prog[1]);

    /* STOP -> ACK -> reboot after the settle delay. */
    send_cmd(BLE_OTA_CMD_STOP, 0);
    ack = last_tx_on(BLE_OTA_CH_COMMAND);
    CHECK(ack && rd16(&ack->data[2]) == BLE_OTA_CMD_STOP, "no STOP ACK");
    CHECK(ack && rd16(&ack->data[4]) == BLE_OTA_CMD_ACK_ACCEPT, "STOP not accepted");
    CHECK(!g_rebooted, "rebooted before the settle delay");

    g_now_us += 1000 * 1000;
    pump();
    CHECK(g_rebooted, "device did not reboot after STOP");

    free(bin);
}

static void test_bad_sector_index(void)
{
    printf("out-of-order sector index\n");
    reset_world();
    send_cmd(BLE_OTA_CMD_START, 8192);

    uint8_t pkt[64] = { 0 };
    wr16(&pkt[0], 5);          /* device is expecting sector 0 */
    pkt[2] = 0;
    ble_ota_proto_enqueue(BLE_OTA_CH_RECV_FW, pkt, 40);
    pump();

    tx_rec_t *ack = last_tx_on(BLE_OTA_CH_RECV_FW);
    CHECK(ack != NULL, "no ACK");
    CHECK(ack && rd16(&ack->data[0]) == 5, "ACK should echo the offending index");
    CHECK(ack && rd16(&ack->data[2]) == BLE_OTA_FW_ACK_INDEX_ERR, "expected INDEX_ERR");
    CHECK(ack && rd16(&ack->data[4]) == 0, "expected-index field should be 0");
}

static void test_bad_sector_crc(void)
{
    printf("corrupted sector CRC\n");
    reset_world();
    send_cmd(BLE_OTA_CMD_START, 512);

    uint8_t body[512];
    memset(body, 0xA5, sizeof(body));

    uint8_t pkt[600];
    wr16(&pkt[0], 0);
    pkt[2] = 0xFF;
    memcpy(&pkt[3], body, sizeof(body));
    wr16(&pkt[3 + sizeof(body)], (uint16_t)(ble_ota_crc16(body, sizeof(body)) ^ 0xFFFF));

    ble_ota_proto_enqueue(BLE_OTA_CH_RECV_FW, pkt, (uint16_t)(3 + sizeof(body) + 2));
    pump();

    tx_rec_t *ack = last_tx_on(BLE_OTA_CH_RECV_FW);
    CHECK(ack && rd16(&ack->data[2]) == BLE_OTA_FW_ACK_CRC_ERR, "expected CRC_ERR");
    CHECK(g_flash_len == 0, "corrupt sector must not reach flash");
}

static void test_bad_command_crc(void)
{
    printf("corrupted command CRC\n");
    reset_world();

    uint8_t pkt[20] = { 0 };
    wr16(&pkt[0], BLE_OTA_CMD_START);
    pkt[2] = 0x00; pkt[3] = 0x10;
    wr16(&pkt[18], 0xDEAD);
    ble_ota_proto_enqueue(BLE_OTA_CH_COMMAND, pkt, sizeof(pkt));
    pump();

    tx_rec_t *ack = last_tx_on(BLE_OTA_CH_COMMAND);
    CHECK(ack && rd16(&ack->data[4]) == BLE_OTA_CMD_ACK_REJECT, "expected REJECT");
    CHECK(!g_ota_open, "OTA must not have been opened");
}

static void test_wrong_command_length(void)
{
    printf("wrong command length\n");
    reset_world();
    uint8_t pkt[12] = { 0 };
    wr16(&pkt[0], BLE_OTA_CMD_START);
    ble_ota_proto_enqueue(BLE_OTA_CH_COMMAND, pkt, sizeof(pkt));
    pump();
    tx_rec_t *ack = last_tx_on(BLE_OTA_CH_COMMAND);
    CHECK(ack && rd16(&ack->data[4]) == BLE_OTA_CMD_ACK_REJECT, "expected REJECT");
}

static void test_fw_before_start(void)
{
    printf("firmware packet before START\n");
    reset_world();
    uint8_t pkt[64] = { 0 };
    ble_ota_proto_enqueue(BLE_OTA_CH_RECV_FW, pkt, sizeof(pkt));
    pump();
    CHECK(last_tx_on(BLE_OTA_CH_RECV_FW) == NULL, "should stay silent, not ACK");
    CHECK(g_flash_len == 0, "nothing should be written");
}

int main(void)
{
    ble_ota_proto_start();

    test_crc_vector();
    test_full_transfer(20000, 463);        /* app's real packet size, ragged tail */
    test_full_transfer(4096, 463);         /* exactly one sector                  */
    test_full_transfer(1, 463);            /* single byte                         */
    test_full_transfer(8192, 20);          /* MTU 23 fallback                     */
    test_full_transfer(65536, 463);        /* 16 sectors                          */
    test_bad_sector_index();
    test_bad_sector_crc();
    test_bad_command_crc();
    test_wrong_command_length();
    test_fw_before_start();

    printf("\n%s\n", g_fail == 0 ? "ALL TESTS PASSED" : "TESTS FAILED");
    return g_fail == 0 ? 0 : 1;
}
