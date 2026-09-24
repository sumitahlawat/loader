/*
 * Host-side test for ads1256.c and mcp23017.c.
 *
 * The real driver sources are compiled against stubs for spi_master, i2c_master
 * and gpio that record every transaction. That makes the command *sequences*
 * testable off-target: whether CS is held across the t6 gap via GPIO, whether
 * the MUX -> SYNC -> WAKEUP -> RDATA order is right, whether a single-pin
 * write does its read-modify-write on OLAT rather than GPIO. Those are exactly
 * the mistakes that are invisible until you have a scope on the bench.
 *
 * CS is now driven as a plain GPIO output (spics_io_num = -1 in the SPI device
 * config) so the driver can hold it low across the t6 gap without relying on
 * SPI_TRANS_CS_KEEP_ACTIVE. The stubs record EV_CS_ASSERT / EV_CS_DEASSERT
 * events from gpio_set_level so tests can verify the GPIO CS sequence.
 *
 * Build and run:
 *   cc -I../main -Istub -o periph_test periph_test.c ../main/ads1256.c ../main/mcp23017.c -lm
 *   ./periph_test
 */

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "ads1256.h"
#include "mcp23017.h"

static int g_fail;
#define CHECK(cond, ...) do {                                     \
        if (!(cond)) { printf("  FAIL: "); printf(__VA_ARGS__);   \
                       printf("\n"); g_fail++; }                  \
    } while (0)

/* ====================================================================== */
/* Recording stubs                                                        */
/* ====================================================================== */

typedef enum {
    EV_TX,
    EV_ACQUIRE,
    EV_RELEASE,
    EV_DELAY_US,
    EV_CS_ASSERT,
    EV_CS_DEASSERT,
    EV_I2C_TX,
    EV_I2C_TXRX,
} ev_kind_t;

typedef struct {
    ev_kind_t kind;
    uint8_t   tx[8];
    uint8_t   rx[8];
    size_t    len;
    size_t    rxlen;
    uint32_t  us;
} event_t;

static event_t g_ev[256];
static int     g_ev_n;

/* GPIO 5 is ADC 0's CS in the tests; record assert/deassert for it. */
#define TEST_CS_GPIO 5

static void record(const event_t *e)
{
    if (g_ev_n < (int)(sizeof(g_ev) / sizeof(g_ev[0]))) {
        g_ev[g_ev_n++] = *e;
    }
}
static void events_reset(void) { g_ev_n = 0; }

/* Bytes the fake ADS1256 will return on the next read transaction. */
static uint8_t g_spi_reply[8];
static size_t  g_spi_reply_len;
static int     g_drdy_level = 0;        /* 0 = data ready */
static int     g_acquire_depth;
static int     g_max_acquire_depth;

const char *esp_err_to_name(esp_err_t e) { (void)e; return "ERR"; }
void esp_rom_delay_us(uint32_t us) { event_t e = { .kind = EV_DELAY_US, .us = us }; record(&e); }
/* Fake timer: always returns 0 so DRDY polling falls through to the level check. */
int64_t esp_timer_get_time(void) { return 0; }

/* --- gpio --- */
esp_err_t gpio_reset_pin(gpio_num_t g) { (void)g; return ESP_OK; }
esp_err_t gpio_config(const gpio_config_t *c) { (void)c; return ESP_OK; }
esp_err_t gpio_set_level(gpio_num_t g, uint32_t l)
{
    if (g == TEST_CS_GPIO) {
        event_t e = { .kind = (l == 0) ? EV_CS_ASSERT : EV_CS_DEASSERT };
        record(&e);
    }
    return ESP_OK;
}
int       gpio_get_level(gpio_num_t g) { (void)g; return g_drdy_level; }
esp_err_t gpio_install_isr_service(int f) { (void)f; return ESP_OK; }
esp_err_t gpio_isr_handler_add(gpio_num_t g, gpio_isr_t fn, void *a) { (void)g; (void)fn; (void)a; return ESP_OK; }
esp_err_t gpio_isr_handler_remove(gpio_num_t g) { (void)g; return ESP_OK; }

/* --- freertos --- */
static int g_sem_obj;
/* mcp23017 uses a mutex; keep the stubs for it */
SemaphoreHandle_t xSemaphoreCreateMutex(void)  { return &g_sem_obj; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t s, uint32_t t) { (void)s; (void)t; return 0; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t s) { (void)s; return 1; }
void vSemaphoreDelete(SemaphoreHandle_t s) { (void)s; }
void vTaskDelay(uint32_t t) { (void)t; }

/* --- spi --- */
static int g_spi_dev_obj;

esp_err_t spi_bus_initialize(spi_host_device_t h, const spi_bus_config_t *c, spi_dma_chan_t d)
{ (void)h; (void)c; (void)d; return ESP_OK; }
esp_err_t spi_bus_free(spi_host_device_t h) { (void)h; return ESP_OK; }

esp_err_t spi_bus_add_device(spi_host_device_t h, const spi_device_interface_config_t *c,
                             spi_device_handle_t *out)
{
    (void)h;
    /* The ADS1256 samples DIN on the falling edge with SCLK idling low. */
    CHECK(c->mode == 1, "SPI mode %u, expected 1", c->mode);
    /* CS must be managed by the driver via GPIO so it can be held across the
     * t6 gap between command and data bytes. Hardware CS would deassert at
     * the end of each transaction, floating MISO to 0xFF. */
    CHECK(c->spics_io_num == -1,
          "spics_io_num = %d; CS must be software-controlled (set to -1)",
          c->spics_io_num);
    *out = (spi_device_handle_t)&g_spi_dev_obj;
    return ESP_OK;
}
esp_err_t spi_bus_remove_device(spi_device_handle_t d) { (void)d; return ESP_OK; }

esp_err_t spi_device_polling_transmit(spi_device_handle_t d, spi_transaction_t *t)
{
    (void)d;
    event_t e = { .kind = EV_TX, .len = t->length / 8 };
    if (t->tx_buffer && e.len <= sizeof(e.tx)) {
        memcpy(e.tx, t->tx_buffer, e.len);
    }
    if (t->rx_buffer) {
        size_t n = e.len < g_spi_reply_len ? e.len : g_spi_reply_len;
        memset(t->rx_buffer, 0, e.len);
        memcpy(t->rx_buffer, g_spi_reply, n);
        memcpy(e.rx, g_spi_reply, n);
        e.rxlen = e.len;
    }
    record(&e);
    return ESP_OK;
}

esp_err_t spi_device_acquire_bus(spi_device_handle_t d, uint32_t w)
{
    (void)d; (void)w;
    event_t e = { .kind = EV_ACQUIRE };
    record(&e);
    if (++g_acquire_depth > g_max_acquire_depth) {
        g_max_acquire_depth = g_acquire_depth;
    }
    return ESP_OK;
}
void spi_device_release_bus(spi_device_handle_t d)
{
    (void)d;
    event_t e = { .kind = EV_RELEASE };
    record(&e);
    g_acquire_depth--;
}
esp_err_t spi_device_get_actual_freq(spi_device_handle_t d, int *khz)
{ (void)d; *khz = 1700; return ESP_OK; }

/* --- i2c --- */
static int      g_i2c_bus_obj, g_i2c_dev_obj;
static uint8_t  g_i2c_regs[0x16];
static bool     g_i2c_probe_ok = true;

esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t *c, i2c_master_bus_handle_t *out)
{ (void)c; *out = (i2c_master_bus_handle_t)&g_i2c_bus_obj; return ESP_OK; }
esp_err_t i2c_master_bus_add_device(i2c_master_bus_handle_t b, const i2c_device_config_t *c,
                                    i2c_master_dev_handle_t *out)
{ (void)b; (void)c; *out = (i2c_master_dev_handle_t)&g_i2c_dev_obj; return ESP_OK; }
esp_err_t i2c_master_bus_rm_device(i2c_master_dev_handle_t d) { (void)d; return ESP_OK; }
esp_err_t i2c_master_probe(i2c_master_bus_handle_t b, uint16_t a, int t)
{ (void)b; (void)a; (void)t; return g_i2c_probe_ok ? ESP_OK : ESP_FAIL; }

esp_err_t i2c_master_transmit(i2c_master_dev_handle_t d, const uint8_t *buf, size_t n, int t)
{
    (void)d; (void)t;
    event_t e = { .kind = EV_I2C_TX, .len = n };
    if (n <= sizeof(e.tx)) memcpy(e.tx, buf, n);
    record(&e);
    /* Model the address pointer auto-incrementing (IOCON.SEQOP = 0). */
    for (size_t i = 1; i < n; i++) {
        uint8_t reg = (uint8_t)(buf[0] + i - 1);
        if (reg < sizeof(g_i2c_regs)) g_i2c_regs[reg] = buf[i];
    }
    return ESP_OK;
}

esp_err_t i2c_master_receive(i2c_master_dev_handle_t d, uint8_t *buf, size_t n, int t)
{ (void)d; (void)buf; (void)n; (void)t; return ESP_OK; }

esp_err_t i2c_master_transmit_receive(i2c_master_dev_handle_t d, const uint8_t *tx, size_t txn,
                                      uint8_t *rx, size_t rxn, int t)
{
    (void)d; (void)t;
    event_t e = { .kind = EV_I2C_TXRX, .len = txn, .rxlen = rxn };
    if (txn <= sizeof(e.tx)) memcpy(e.tx, tx, txn);
    for (size_t i = 0; i < rxn; i++) {
        uint8_t reg = (uint8_t)(tx[0] + i);
        rx[i] = (reg < sizeof(g_i2c_regs)) ? g_i2c_regs[reg] : 0;
        if (i < sizeof(e.rx)) e.rx[i] = rx[i];
    }
    record(&e);
    return ESP_OK;
}

/* ====================================================================== */
/* Helpers                                                                */
/* ====================================================================== */

/* Nth SPI transaction, ignoring delays and bus acquire/release. */
static event_t *nth_tx(int n)
{
    int seen = 0;
    for (int i = 0; i < g_ev_n; i++) {
        if (g_ev[i].kind == EV_TX && seen++ == n) {
            return &g_ev[i];
        }
    }
    return NULL;
}
static int tx_count(void)
{
    int n = 0;
    for (int i = 0; i < g_ev_n; i++) if (g_ev[i].kind == EV_TX) n++;
    return n;
}
/* Total microseconds of busy-wait requested between two SPI transactions. */
static uint32_t delay_between_tx(int a, int b)
{
    int seen = -1;
    uint32_t us = 0;
    for (int i = 0; i < g_ev_n; i++) {
        if (g_ev[i].kind == EV_TX) {
            seen++;
            if (seen >= b) break;
        } else if (g_ev[i].kind == EV_DELAY_US && seen == a) {
            us += g_ev[i].us;
        }
    }
    return us;
}

/*
 * Returns true if CS is not deasserted between tx[a] and tx[b].
 * Used to verify the driver holds CS low across the t6 gap via GPIO.
 */
static bool cs_held_between_tx(int a, int b)
{
    int seen = -1;
    for (int i = 0; i < g_ev_n; i++) {
        if (g_ev[i].kind == EV_TX) {
            seen++;
            if (seen >= b) break;
        }
        if (g_ev[i].kind == EV_CS_DEASSERT && seen == a) {
            return false;   /* CS went high before tx[b] */
        }
    }
    return true;
}

/*
 * Returns true if a CS_ASSERT event appears somewhere before tx[n].
 */
static bool cs_asserted_before_tx(int n)
{
    int seen = 0;
    for (int i = 0; i < g_ev_n; i++) {
        if (g_ev[i].kind == EV_TX) {
            if (seen == n) break;
            seen++;
        }
        if (g_ev[i].kind == EV_CS_ASSERT && seen == n) {
            return true;
        }
    }
    return false;
}

static event_t *nth_i2c(int n)
{
    int seen = 0;
    for (int i = 0; i < g_ev_n; i++) {
        if ((g_ev[i].kind == EV_I2C_TX || g_ev[i].kind == EV_I2C_TXRX) && seen++ == n) {
            return &g_ev[i];
        }
    }
    return NULL;
}

static ads1256_handle_t make_adc(void)
{
    ads1256_config_t cfg = ADS1256_CONFIG_DEFAULT();
    cfg.host      = SPI3_HOST;
    cfg.cs_gpio   = TEST_CS_GPIO;
    cfg.drdy_gpio = 25;
    cfg.rate      = ADS1256_RATE_1000SPS;
    cfg.pga       = ADS1256_PGA_1;

    /* Init reads DRATE back; hand it the value it just wrote. */
    g_spi_reply[0] = (uint8_t)ADS1256_RATE_1000SPS;
    g_spi_reply_len = 1;

    ads1256_handle_t h = NULL;
    esp_err_t err = ads1256_add(&cfg, &h);
    CHECK(err == ESP_OK, "ads1256_add failed: 0x%x", err);
    return h;
}

/* ====================================================================== */
/* ADS1256 tests                                                          */
/* ====================================================================== */

static void test_ads_init_probe(void)
{
    printf("ads1256: init probes the device\n");
    events_reset();
    g_max_acquire_depth = 0;

    ads1256_handle_t h = make_adc();
    CHECK(h != NULL, "no handle");

    /* First command out must be the software reset. */
    event_t *t0 = nth_tx(0);
    CHECK(t0 && t0->len == 1 && t0->tx[0] == ADS1256_CMD_RESET,
          "first transaction is not RESET (0xFE)");

    /* CS must be asserted around that RESET command. */
    CHECK(cs_asserted_before_tx(0), "CS not asserted before RESET command");

    ads1256_remove(h);
}

static void test_ads_init_rejects_missing_device(void)
{
    printf("ads1256: init fails when the readback does not match\n");
    events_reset();

    ads1256_config_t cfg = ADS1256_CONFIG_DEFAULT();
    cfg.cs_gpio = TEST_CS_GPIO; cfg.drdy_gpio = 25;
    cfg.rate = ADS1256_RATE_1000SPS;

    g_spi_reply[0] = 0xFF;              /* floating MISO */
    g_spi_reply_len = 1;

    ads1256_handle_t h = NULL;
    esp_err_t err = ads1256_add(&cfg, &h);
    CHECK(err == ESP_ERR_NOT_FOUND, "expected ESP_ERR_NOT_FOUND, got 0x%x", err);
}

static void test_ads_sclk_limit(void)
{
    printf("ads1256: init rejects SCLK above fCLKIN/4\n");
    ads1256_config_t cfg = ADS1256_CONFIG_DEFAULT();
    cfg.cs_gpio = TEST_CS_GPIO; cfg.drdy_gpio = 25;
    cfg.fclkin_hz = 7680000;
    cfg.sclk_hz   = 2000000;            /* limit is 1.92 MHz */

    ads1256_handle_t h = NULL;
    CHECK(ads1256_add(&cfg, &h) == ESP_ERR_INVALID_ARG, "2 MHz SCLK was accepted");
}

static void test_ads_read_sequence(void)
{
    printf("ads1256: read_channel command sequence\n");
    ads1256_handle_t h = make_adc();
    if (!h) return;

    events_reset();
    g_max_acquire_depth = 0;
    /* +1 LSB. */
    g_spi_reply[0] = 0x00; g_spi_reply[1] = 0x00; g_spi_reply[2] = 0x01;
    g_spi_reply_len = 3;

    int32_t raw = 0;
    esp_err_t err = ads1256_read_channel(h, ADS1256_AIN3, ADS1256_AINCOM, &raw);
    CHECK(err == ESP_OK, "read_channel failed: 0x%x", err);
    CHECK(raw == 1, "raw = %d, expected 1", raw);

    CHECK(tx_count() == 5, "%d SPI transactions, expected 5", tx_count());

    event_t *t = nth_tx(0);
    CHECK(t && t->len == 3 && t->tx[0] == (ADS1256_CMD_WREG | ADS1256_REG_MUX) &&
          t->tx[1] == 0x00 && t->tx[2] == 0x38,
          "expected WREG MUX = 0x38 (AIN3 vs AINCOM)");

    t = nth_tx(1);
    CHECK(t && t->len == 1 && t->tx[0] == ADS1256_CMD_SYNC, "expected SYNC");

    t = nth_tx(2);
    CHECK(t && t->len == 1 && t->tx[0] == ADS1256_CMD_WAKEUP, "expected WAKEUP");

    t = nth_tx(3);
    CHECK(t && t->len == 1 && t->tx[0] == ADS1256_CMD_RDATA, "expected RDATA");

    /* CS must stay asserted (GPIO low) between RDATA command (tx[3]) and the
     * 3-byte data read (tx[4]) -- that is the t6 gap. */
    CHECK(cs_held_between_tx(3, 4), "RDATA must hold CS across the t6 gap");

    t = nth_tx(4);
    CHECK(t && t->len == 3, "must clock out all 24 bits or DRDY never releases");

    /* t11 after SYNC is 24 tCLKIN = 3.13 us; t6 before the data is 50 = 6.51 us. */
    CHECK(delay_between_tx(1, 2) >= 4, "SYNC -> WAKEUP gap too short (t11 = 24 tCLKIN)");
    CHECK(delay_between_tx(3, 4) >= 7, "RDATA -> data gap too short (t6 = 50 tCLKIN)");

    CHECK(g_max_acquire_depth == 1, "bus acquire not balanced (depth %d)", g_max_acquire_depth);
    CHECK(g_acquire_depth == 0, "bus left acquired");

    ads1256_remove(h);
}

static void test_ads_sign_extension(void)
{
    printf("ads1256: 24-bit sign extension\n");
    ads1256_handle_t h = make_adc();
    if (!h) return;

    const struct { uint8_t b[3]; int32_t want; } cases[] = {
        { { 0x00, 0x00, 0x00 },       0 },
        { { 0x00, 0x00, 0x01 },       1 },
        { { 0x7F, 0xFF, 0xFF },  8388607 },   /* positive full scale */
        { { 0xFF, 0xFF, 0xFF },      -1 },
        { { 0x80, 0x00, 0x00 }, -8388608 },   /* negative full scale */
        { { 0xFF, 0x00, 0x00 },  -65536 },
    };

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        events_reset();
        memcpy(g_spi_reply, cases[i].b, 3);
        g_spi_reply_len = 3;
        int32_t raw = 0;
        ads1256_read_channel(h, ADS1256_AIN0, ADS1256_AINCOM, &raw);
        CHECK(raw == cases[i].want, "%02x%02x%02x -> %d, expected %d",
              cases[i].b[0], cases[i].b[1], cases[i].b[2], raw, cases[i].want);
    }
    ads1256_remove(h);
}

static void test_ads_volts(void)
{
    printf("ads1256: raw -> volts\n");
    ads1256_handle_t h = make_adc();
    if (!h) return;

    /* volts = raw * 2*Vref / (gain * (2^23 - 1)); Vref = 2.5 V. */
    float v = ads1256_raw_to_volts(h, 8388607);
    CHECK(fabsf(v - 5.0f) < 1e-5f, "PGA 1 full scale = %f V, expected 5.0", v);

    v = ads1256_raw_to_volts(h, -8388607);
    CHECK(fabsf(v + 5.0f) < 1e-5f, "PGA 1 negative full scale = %f V, expected -5.0", v);

    v = ads1256_raw_to_volts(h, 1);
    CHECK(fabsf(v - 596.0464e-9f) < 1e-12f, "PGA 1 LSB = %g V, expected 596.05 nV", v);

    events_reset();
    ads1256_set_pga(h, ADS1256_PGA_64);
    v = ads1256_raw_to_volts(h, 8388607);
    CHECK(fabsf(v - 0.078125f) < 1e-6f, "PGA 64 full scale = %f V, expected 0.078125", v);

    ads1256_remove(h);
}

static void test_ads_mux_encoding(void)
{
    printf("ads1256: MUX nibble encoding\n");
    ads1256_handle_t h = make_adc();
    if (!h) return;

    const struct { int pair; uint8_t want; } diffs[] = {
        { 0, 0x01 }, { 1, 0x23 }, { 2, 0x45 }, { 3, 0x67 },
    };
    for (size_t i = 0; i < sizeof(diffs) / sizeof(diffs[0]); i++) {
        events_reset();
        g_spi_reply[0] = g_spi_reply[1] = g_spi_reply[2] = 0;
        g_spi_reply_len = 3;
        int32_t raw;
        ads1256_read_differential(h, diffs[i].pair, &raw);
        event_t *t = nth_tx(0);
        CHECK(t && t->tx[2] == diffs[i].want, "pair %d -> MUX 0x%02x, expected 0x%02x",
              diffs[i].pair, t ? t->tx[2] : 0, diffs[i].want);
    }

    for (int ch = 0; ch < 8; ch++) {
        events_reset();
        g_spi_reply_len = 3;
        int32_t raw;
        ads1256_read_single_ended(h, (ads1256_ain_t)ch, &raw);
        event_t *t = nth_tx(0);
        const uint8_t want = (uint8_t)((ch << 4) | ADS1256_AINCOM);
        CHECK(t && t->tx[2] == want, "AIN%d vs AINCOM -> 0x%02x, expected 0x%02x",
              ch, t ? t->tx[2] : 0, want);
    }
    ads1256_remove(h);
}

static void test_ads_rreg_holds_cs(void)
{
    printf("ads1256: RREG holds CS across t6\n");
    ads1256_handle_t h = make_adc();
    if (!h) return;

    events_reset();
    g_spi_reply[0] = 0x35;
    g_spi_reply_len = 1;

    uint8_t v = 0;
    CHECK(ads1256_read_reg(h, ADS1256_REG_STATUS, &v) == ESP_OK, "read_reg failed");
    CHECK(v == 0x35, "read_reg returned 0x%02x", v);

    /* tx[0] = 2-byte RREG frame (opcode|reg, count-1) */
    event_t *t = nth_tx(0);
    CHECK(t && t->len == 2 && t->tx[0] == (ADS1256_CMD_RREG | ADS1256_REG_STATUS) &&
          t->tx[1] == 0x00, "RREG frame wrong (opcode|reg, then count-1)");

    /* CS must stay asserted (GPIO low) between tx[0] (command) and tx[1] (data). */
    CHECK(cs_held_between_tx(0, 1), "RREG command must hold CS across the t6 gap");

    /* t6 delay must be present between the RREG command bytes and the read byte. */
    CHECK(delay_between_tx(0, 1) >= 7, "t6 gap missing or too short after RREG");

    CHECK(g_acquire_depth == 0, "bus left acquired");

    ads1256_remove(h);
}

/* ====================================================================== */
/* MCP23017 tests                                                         */
/* ====================================================================== */

static mcp23017_handle_t make_ioexp(void)
{
    memset(g_i2c_regs, 0, sizeof(g_i2c_regs));
    g_i2c_probe_ok = true;

    mcp23017_config_t cfg = MCP23017_CONFIG_DEFAULT();
    cfg.bus = (i2c_master_bus_handle_t)&g_i2c_bus_obj;

    mcp23017_handle_t h = NULL;
    esp_err_t err = mcp23017_add(&cfg, &h);
    CHECK(err == ESP_OK, "mcp23017_add failed: 0x%x", err);
    return h;
}

static void test_mcp_init(void)
{
    printf("mcp23017: init forces BANK 0 and the power-on state\n");
    events_reset();
    mcp23017_handle_t h = make_ioexp();
    if (!h) return;

    /* First write must target 0x05: IOCON in the BANK=1 map, harmless in BANK=0. */
    event_t *e = nth_i2c(0);
    CHECK(e && e->kind == EV_I2C_TX && e->len == 2 && e->tx[0] == 0x05 && e->tx[1] == 0x00,
          "first write should be 0x05 <- 0x00 to escape BANK 1");

    e = nth_i2c(1);
    CHECK(e && e->tx[0] == MCP23017_REG_IOCON && e->tx[1] == 0x00,
          "second write should clear IOCON");

    CHECK(g_i2c_regs[MCP23017_REG_IODIRA] == 0xFF, "IODIRA not reset to inputs");
    CHECK(g_i2c_regs[MCP23017_REG_IODIRB] == 0xFF, "IODIRB not reset to inputs");
    CHECK(g_i2c_regs[MCP23017_REG_GPPUA] == 0x00, "GPPUA not cleared");
    CHECK(g_i2c_regs[MCP23017_REG_OLATB] == 0x00, "OLATB not cleared");

    mcp23017_remove(h);
}

static void test_mcp_address_range(void)
{
    printf("mcp23017: rejects an out-of-range address\n");
    mcp23017_config_t cfg = MCP23017_CONFIG_DEFAULT();
    cfg.bus = (i2c_master_bus_handle_t)&g_i2c_bus_obj;
    cfg.address = 0x3C;
    mcp23017_handle_t h = NULL;
    CHECK(mcp23017_add(&cfg, &h) == ESP_ERR_INVALID_ARG, "0x3C was accepted");
}

static void test_mcp_port_registers(void)
{
    printf("mcp23017: port A/B register pairing\n");
    mcp23017_handle_t h = make_ioexp();
    if (!h) return;

    mcp23017_set_direction(h, MCP23017_PORTA, 0x0F);
    mcp23017_set_direction(h, MCP23017_PORTB, 0xF0);
    CHECK(g_i2c_regs[MCP23017_REG_IODIRA] == 0x0F, "IODIRA = 0x%02x", g_i2c_regs[MCP23017_REG_IODIRA]);
    CHECK(g_i2c_regs[MCP23017_REG_IODIRB] == 0xF0, "IODIRB = 0x%02x", g_i2c_regs[MCP23017_REG_IODIRB]);

    mcp23017_set_pullups(h, MCP23017_PORTB, 0xAA);
    CHECK(g_i2c_regs[MCP23017_REG_GPPUB] == 0xAA, "GPPUB = 0x%02x", g_i2c_regs[MCP23017_REG_GPPUB]);

    mcp23017_set_polarity(h, MCP23017_PORTA, 0x55);
    CHECK(g_i2c_regs[MCP23017_REG_IPOLA] == 0x55, "IPOLA = 0x%02x", g_i2c_regs[MCP23017_REG_IPOLA]);

    mcp23017_remove(h);
}

static void test_mcp_write_pin_uses_olat(void)
{
    printf("mcp23017: single-pin write does read-modify-write on OLAT\n");
    mcp23017_handle_t h = make_ioexp();
    if (!h) return;

    /* GPIO reads back something different from the latch -- a loaded output
     * pin. A driver that RMWs through GPIO would corrupt the other bits. */
    g_i2c_regs[MCP23017_REG_OLATA] = 0x0F;
    g_i2c_regs[MCP23017_REG_GPIOA] = 0x00;

    events_reset();
    CHECK(mcp23017_write_pin(h, MCP23017_PORTA, 7, true) == ESP_OK, "write_pin failed");
    CHECK(g_i2c_regs[MCP23017_REG_OLATA] == 0x8F,
          "OLATA = 0x%02x, expected 0x8F (0x0F with bit 7 set)", g_i2c_regs[MCP23017_REG_OLATA]);

    event_t *e = nth_i2c(0);
    CHECK(e && e->kind == EV_I2C_TXRX && e->tx[0] == MCP23017_REG_OLATA,
          "read-modify-write should read OLATA, not GPIOA");

    /* Clearing a bit that is already clear should not generate a bus write. */
    events_reset();
    mcp23017_write_pin(h, MCP23017_PORTA, 4, false);
    int writes = 0;
    for (int i = 0; i < g_ev_n; i++) if (g_ev[i].kind == EV_I2C_TX) writes++;
    CHECK(writes == 0, "no-op pin write still issued %d bus writes", writes);

    CHECK(mcp23017_write_pin(h, MCP23017_PORTA, 8, true) == ESP_ERR_INVALID_ARG,
          "pin 8 was accepted");

    mcp23017_remove(h);
}

static void test_mcp_read_write_all(void)
{
    printf("mcp23017: 16-bit access byte order\n");
    mcp23017_handle_t h = make_ioexp();
    if (!h) return;

    g_i2c_regs[MCP23017_REG_GPIOA] = 0x34;
    g_i2c_regs[MCP23017_REG_GPIOB] = 0x12;

    uint16_t v = 0;
    CHECK(mcp23017_read_all(h, &v) == ESP_OK, "read_all failed");
    CHECK(v == 0x1234, "read_all = 0x%04x, expected 0x1234 (A low, B high)", v);

    events_reset();
    CHECK(mcp23017_write_all(h, 0xBEEF) == ESP_OK, "write_all failed");
    event_t *e = nth_i2c(0);
    CHECK(e && e->len == 3 && e->tx[0] == MCP23017_REG_OLATA &&
          e->tx[1] == 0xEF && e->tx[2] == 0xBE,
          "write_all should be one 3-byte burst from OLATA, A then B");
    CHECK(g_i2c_regs[MCP23017_REG_OLATA] == 0xEF, "OLATA = 0x%02x", g_i2c_regs[MCP23017_REG_OLATA]);
    CHECK(g_i2c_regs[MCP23017_REG_OLATB] == 0xBE, "OLATB = 0x%02x", g_i2c_regs[MCP23017_REG_OLATB]);

    /* read_all must be a single transaction, not two register reads. */
    events_reset();
    mcp23017_read_all(h, &v);
    int reads = 0;
    for (int i = 0; i < g_ev_n; i++) if (g_ev[i].kind == EV_I2C_TXRX) reads++;
    CHECK(reads == 1, "read_all took %d transactions, expected 1", reads);

    mcp23017_remove(h);
}

static void test_mcp_read_pin(void)
{
    printf("mcp23017: pin read\n");
    mcp23017_handle_t h = make_ioexp();
    if (!h) return;

    g_i2c_regs[MCP23017_REG_GPIOB] = 0b01000010;
    bool level = false;
    CHECK(mcp23017_read_pin(h, MCP23017_PORTB, 1, &level) == ESP_OK && level,
          "B1 should read high");
    CHECK(mcp23017_read_pin(h, MCP23017_PORTB, 6, &level) == ESP_OK && level,
          "B6 should read high");
    CHECK(mcp23017_read_pin(h, MCP23017_PORTB, 0, &level) == ESP_OK && !level,
          "B0 should read low");

    mcp23017_remove(h);
}

int main(void)
{
    test_ads_init_probe();
    test_ads_init_rejects_missing_device();
    test_ads_sclk_limit();
    test_ads_read_sequence();
    test_ads_sign_extension();
    test_ads_volts();
    test_ads_mux_encoding();
    test_ads_rreg_holds_cs();

    test_mcp_init();
    test_mcp_address_range();
    test_mcp_port_registers();
    test_mcp_write_pin_uses_olat();
    test_mcp_read_write_all();
    test_mcp_read_pin();

    printf("\n%s\n", g_fail == 0 ? "ALL TESTS PASSED" : "TESTS FAILED");
    return g_fail == 0 ? 0 : 1;
}
