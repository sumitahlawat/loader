# ESP32 BLE OTA — ESP-IDF v6.1

Firmware update over BLE using Espressif's OTA GATT profile (service `0x8018`), so
the stock **ESP BLE OTA** phone app can scan for the board, connect and push a new
`.bin` with no custom tooling on your side.

Self-contained: NimBLE + `esp_ota_ops` only. No managed components, nothing from
`esp-iot-solution` to keep in sync.

## Layout

```
CMakeLists.txt              project
partitions.csv              4 MB layout: ota_0 / ota_1, 1.5 MB each
sdkconfig.defaults          NimBLE, MTU 512, rollback enabled
sdkconfig.defaults.esp32    ESP32: BLE-only controller, mbuf pool sized for OTA
main/
  ble_ota.h                 protocol constants + the wire format, documented
  ble_ota_gatts.c           NimBLE host, GATT table, advertising, indications
  ble_ota_proto.c           packet parsing, CRC, sector assembly, flash writes
  custom_svc.c/.h           application service: version / control / status
  ads1256.c/.h              24-bit SPI ADC driver (x2 on one bus)
  mcp23017.c/.h             16-bit I2C GPIO expander driver
  board_periph.c/.h         Kconfig pin map -> driver handles
  adc_monitor.c/.h          task sweeping all 16 ADC channels
  main.c                    boot, rollback confirmation, start-up
  Kconfig.projbuild         BLE settings and the board pin map
test/
  host_test.c               ble_ota_proto.c against a simulated phone app
  periph_test.c             ads1256.c / mcp23017.c against recording bus stubs
```

## Build

```bash
idf.py set-target esp32
idf.py build flash monitor
```

`set-target esp32` picks up `sdkconfig.defaults.esp32` on top of the shared
defaults. It also builds unchanged for esp32s3 / esp32c3 / esp32c6 / esp32h2 —
those targets just don't need the ESP32-specific file.

Assumes 4 MB flash. For 8/16 MB, bump `CONFIG_ESPTOOLPY_FLASHSIZE` and grow the
`ota_0` / `ota_1` entries in `partitions.csv` together.

### ESP32-specific settings

Three things differ from the other targets, all handled in
`sdkconfig.defaults.esp32`:

- **Dual-mode controller.** `CONFIG_BTDM_CTRL_MODE_BLE_ONLY=y` drops Classic BT.
  On this target `nimble_port_init()` also calls
  `esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT)` itself, so the Classic
  controller RAM goes back to the heap with no app code. (That only works if you
  let `nimble_port_init()` bring up the controller — calling
  `esp_bt_controller_init()` yourself first makes the release fail silently.)
- **mbuf pool.** The ESP32's msys_1 pool defaults to 12 × 256 bytes. Each
  463-byte OTA packet takes two blocks, so with several in flight plus outgoing
  indications the pool runs dry — which manifests as dropped writes and a stalled
  transfer, not a clean error. Raised to 24 blocks (~3 KB of heap).
  The symbol is `CONFIG_BT_NIMBLE_MSYS_1_BLOCK_COUNT`; the underscore-free
  `MSYS1` spelling is deprecated and only resolves through a rename shim.
- **Connection slots.** `CONFIG_BTDM_CTRL_BLE_MAX_CONN=1` instead of the default
  3, saving ~2 KB of static DRAM in the controller.

The ESP32 is BLE 4.2 and supports Data Length Extension, so a 500-byte ATT write
is carried in three link-layer fragments. There is no Kconfig knob for DLE on
this target — the link layer lives in the closed-source controller and it is on
by default.

## Updating the device

**The device only advertises for the first 60 seconds after power-on.** Start the
update inside that window, or reset the board to reopen it.

1. Build the *new* image. Bump `CONFIG_BLE_OTA_FW_REVISION` in menuconfig first so
   the serial log tells you plainly whether the update landed.
2. Copy `build/ble_ota.bin` to the phone.
3. Power-cycle or reset the board, then open
   [ESP BLE OTA](https://github.com/EspressifApps/esp-ble-ota-android/releases/tag/rc),
   scan, pick **MYLOADER**, choose the file, start.
4. The device writes each 4 KB sector as it arrives, ACKs it, and reboots into the
   new partition once the client sends STOP.

Serial output on a successful run:

```
I ads1256: ready on CS 5 / DRDY 25, PGA 1, rate 0xa1
I ads1256: ready on CS 27 / DRDY 26, PGA 1, rate 0xa1
I mcp23017: ready at 0x27, 400000 Hz
I adc_mon: sweeping 16 channels every 1000 ms
I custom_svc: registered, version 000000000001
I ble_ota_gatts: advertising for 59842 ms
I ble_ota_gatts: advertising as "MYLOADER" (service 0x8018)
I ble_ota_gatts: connected, handle=1
I ble_ota_gatts: MTU negotiated: 500 (max fw payload 494 bytes)
I ble_ota_gatts: subscribe ch0 notify=0 indicate=1
I ble_ota: OTA start: 812336 bytes -> partition 'ota_1' @ 0x00190000
I ble_ota: OTA complete: 812336 bytes verified, next boot = 'ota_1'
I ble_ota: STOP received, rebooting into the new image
```

## Advertising window

The radio is discoverable for `CONFIG_BLE_OTA_ADV_WINDOW_MS` (60 s by default)
and then goes quiet, so the board is only exposed during a start-up update
window. Set it to 0 to advertise indefinitely.

Details that matter in practice:

- **Measured from power-on, not from BLE init.** The window is armed against
  `esp_timer`'s clock, which starts at boot, minus the time already spent
  booting — so the deadline does not drift with how long start-up takes.
- **Closing the window never touches an existing connection.** It calls
  `ble_gap_adv_stop()` only. An update running at the 60 s mark carries on to
  completion.
- **The countdown does not pause while connected.** A client that connects at
  55 s finds the beacon gone when it disconnects.
- **One exception, and it is the important one:** if the link drops with an
  image half-written, advertising reopens even though the window has closed.
  Without that, a dropped connection would leave a partially programmed board
  needing a power cycle before it could be retried.

For an update window on demand — a button, a command over the custom service, a
condition in your own code — rather than only at power-on:

```c
ble_ota_adv_reopen(60000);   /* discoverable again for 60 s; 0 = indefinitely */
ble_ota_adv_close();         /* stop early */
bool on = ble_ota_adv_active();
```

## Custom service

A second, application-owned service is registered alongside the OTA one.

| UUID | Name | Properties | Payload |
| --- | --- | --- | --- |
| `5f6d0001-9b3d-4c1e-8a77-2e1c7f4d9b60` | service | — | — |
| `5f6d0002-…` | Version | read | 6 raw bytes, `00 00 00 00 00 01` |
| `5f6d0003-…` | Control | write, write-no-rsp | up to 64 bytes, logged as hex |
| `5f6d0004-…` | Status | notify | `uint32` LE counter, 1 Hz while subscribed |

Each characteristic carries a `0x2901` user description, so nRF Connect shows
"Version" / "Control" / "Status" instead of bare UUIDs.

The version is read-only over BLE. To change it locally — after an OTA, say —
call `custom_svc_set_version()`. The other handles worth knowing:

```c
uint8_t v[6] = { 0, 0, 0, 0, 0, 2 };
custom_svc_set_version(v);

uint8_t buf[64];
uint16_t n = custom_svc_get_last_write(buf, sizeof(buf));

custom_svc_notify(payload, len);   /* any task; no-op if nobody subscribed */
```

To carry real data instead of the counter, replace the body of `notify_task()`
in `custom_svc.c`, or delete that task and call `custom_svc_notify()` from
wherever your data actually originates.

The 128-bit service UUID is 18 bytes of advertising data, which will not fit
beside the device name in the 31-byte advertisement — it goes in the **scan
response** instead. The OTA app finds the device from the primary advertisement
regardless, and generic scanners pick up both.

Registration order matters slightly: NimBLE accepts several
`ble_gatts_count_cfg()` / `ble_gatts_add_svcs()` rounds before the server
starts, so `custom_svc.c` owns its own attribute table rather than being spliced
into the OTA one. Add further services the same way — one `*_init()` call from
`ble_ota_gatts_start()`, before `nimble_port_freertos_init()`.

## Peripherals

Two ADS1256 24-bit ADCs on one SPI bus and one MCP23017 I/O expander on I2C.
Both drivers take plain config structs and know nothing about Kconfig;
`board_periph.c` is the only file that reads the pin map, so a second board can
call `ads1256_add()` / `mcp23017_add()` with its own numbers.

Default pin map (all safe on WROOM and WROVER, no strapping pins):

| Signal | GPIO | Notes |
| --- | --- | --- |
| SCLK / MISO / MOSI | 18 / 19 / 23 | SPI3 IOMUX pins — avoids the GPIO matrix |
| ADC 0 CS / DRDY | 5 / 25 | |
| ADC 1 CS / DRDY | 27 / 26 | |
| SDA / SCL | 21 / 22 | external 2.2k–4.7k pull-ups |

The MCP23017 is addressed at **0x27** — A2/A1/A0 all tied high.

```c
int32_t raw;
ads1256_read_single_ended(board_adc(0), ADS1256_AIN3, &raw);   /* AIN3 vs AINCOM */
float v = ads1256_raw_to_volts(board_adc(0), raw);

ads1256_read_differential(board_adc(1), 0, &raw);              /* AIN0 - AIN1 */
ads1256_set_pga(board_adc(1), ADS1256_PGA_64);
ads1256_set_rate(board_adc(1), ADS1256_RATE_50SPS);

mcp23017_set_direction(board_ioexp(), MCP23017_PORTA, 0x0F);   /* A0-A3 in */
mcp23017_set_pullups(board_ioexp(), MCP23017_PORTA, 0x0F);
mcp23017_write_pin(board_ioexp(), MCP23017_PORTB, 3, true);
uint16_t pins; mcp23017_read_all(board_ioexp(), &pins);        /* A low, B high */
```

### ADC monitor

A background task sweeps all 16 single-ended channels — AIN0–AIN7 on each ADC
against AINCOM — once a second and logs them:

```
I adc_mon: sweeping 16 channels every 1000 ms
I adc_mon: ADC0 V: +1.234567 -0.000123 +2.500000 +0.000000 +0.000001 -0.000002 +0.000000 +0.000001
I adc_mon: ADC1 V: +0.000000 +0.000000      ----      ----      ----      ----      ----      ----
```

Channel index maps to hardware as 0–7 → ADC 0, 8–15 → ADC 1. The latest sweep is
kept for your own code:

```c
float volts[ADC_MONITOR_CHANNELS];
bool  valid[ADC_MONITOR_CHANNELS];
if (adc_monitor_get_volts(volts, valid)) { /* ... */ }
```

A channel whose ADC is missing, or whose last read failed, comes back marked
invalid and prints as `----` rather than as a plausible-looking 0.000000 — a
silent zero from a dead ADC is worse than an obvious gap.

Two things to keep in mind:

- **A sweep is not instant.** Each `read_channel` costs about two conversion
  periods, so 16 channels take ~40 ms at the 1000 SPS default but would need
  13 s at 2.5 SPS. If a sweep outlasts the period the task logs a warning and
  resyncs its cadence rather than free-running or firing 16 times in a row
  trying to catch up.
- **`%f` must work in printf.** `sdkconfig.defaults` sets
  `CONFIG_LIBC_NEWLIB_NANO_FORMAT=n` for that reason — nano formatting drops
  floating point support and would turn every one of those lines into a literal
  `f` rather than failing the build. (The symbol was `CONFIG_NEWLIB_NANO_FORMAT`
  before the v6.0 newlib → libc rename.)

Turn the task off, or change its cadence, under `Board Peripherals → ADS1256`.

### ADS1256 notes

Every value in the driver comes from datasheet SBAS288K, and the ones that bite:

- **SPI mode 1.** SCLK idles low, DIN is sampled on the falling edge and DOUT
  changes on the rising edge.
- **SCLK ≤ fCLKIN/4**, i.e. 1.92 MHz with the usual 7.68 MHz crystal. The default
  is 1.7 MHz because the ESP32 divides 80 MHz by an integer and can land above
  the request; `ads1256_add()` checks the *achieved* frequency and refuses to run
  over the limit rather than producing quietly corrupt data.
- **CS must stay asserted across a gap in clocking.** RREG and RDATA both need
  t6 = 50·tCLKIN (6.5 µs) between the command and the first bit of the reply.
  ESP-IDF drops hardware CS at the end of every transaction, so those sequences
  run inside `spi_device_acquire_bus()` with `SPI_TRANS_CS_KEEP_ACTIVE` — a flag
  the driver rejects outright unless the bus was acquired first.
- **All 24 bits must be clocked out.** DRDY only returns high once the full
  conversion has been read; a short read wedges the part until the next update.
- **A reset has no specified settling time.** The datasheet says "wait for DRDY
  to go low", because a self-calibration runs automatically. Any fixed
  millisecond delay you see in other drivers is that author's guess.
- **`RESET` command ≠ `RESET` pin.** The command leaves ADCON's CLK bits alone,
  so the driver always rewrites the full configuration after a reset instead of
  assuming a known state.
- Reads set the MUX then `SYNC` + `WAKEUP` and wait for DRDY, costing about two
  conversion periods. The faster pipelined sequence in Figure 19 returns the
  *previous* channel's conversion — a well-known way to end up with every
  reading attributed to the wrong input.

Sharing the bus is fine: DOUT goes high-Z whenever CS is high. DRDY does **not** —
it has no documented high-impedance state, so each part needs its own DRDY GPIO
and the two must never be wired together.

### MCP23017 notes

- `mcp23017_add()` writes to register `0x05` before anything else. That is IOCON
  in the `BANK=1` map and harmlessly GPINTENB in the `BANK=0` map, so a part left
  in `BANK=1` by earlier firmware still comes up with the expected register
  layout. It then restores the power-on state and reads IODIRA back to confirm.
- Single-pin writes read-modify-write **OLAT**, not GPIO. Reading GPIO returns
  the pin state, which for a loaded or contended output is not what was written —
  feeding that back into a write is how neighbouring outputs mysteriously flip.
- Polled only, as configured. `GPINTEN` / `DEFVAL` / `INTCON` / `INTF` / `INTCAP`
  are named in the header and reachable via `mcp23017_read_reg()` /
  `mcp23017_write_reg()` if you add an ISR later.
- The ESP32's internal pull-ups are ~45 kΩ, too weak for reliable 400 kHz. Fit
  external resistors; the Kconfig option exists for breadboard bring-up only.

## The OTA protocol, briefly

Service `0x8018` with four characteristics — `0x8020` firmware in / ACK out,
`0x8021` progress, `0x8022` commands, `0x8023` vendor channel.

The client sends a 20-byte START carrying the image length, then the image in
4096-byte sectors. Each sector is split into packets of `MTU - 3 - 3` bytes,
prefixed with `[sector index LE][sequence]`. The sector's final packet is marked
with sequence `0xFF` and carries a trailing little-endian CRC-16 over the whole
sector. The device replies with one 20-byte ACK per sector; the client sends the
next sector only after a successful ACK. A STOP command ends the transfer.

CRC is CRC-16/XMODEM — poly `0x1021`, init `0x0000`, no reflection, no final XOR.

`main/ble_ota.h` has the full byte-level layout in the header comment.

## Things that will silently break app compatibility

These are the traps, all handled here, all worth knowing if you modify the code:

- **All four characteristics must exist.** The app's "Start OTA" button stays
  disabled unless it discovers `0x8020`, `0x8021`, `0x8022` *and* `0x8023`, and its
  CCCD-write chain stalls forever if one is missing — even though it never reads
  progress or vendor data.
- **Indications, not notifications.** The app writes `ENABLE_INDICATION_VALUE` to
  every CCCD. Declaring only `NOTIFY` means your ACKs are dropped and the transfer
  hangs with no error.
- **MTU ≥ 466.** The app requests 500 and then hardcodes a 463-byte packet size
  whenever the exchange succeeds — it ignores the negotiated value. NimBLE's
  default preferred MTU of 256 is not enough, hence
  `CONFIG_BT_NIMBLE_ATT_PREFERRED_MTU=512`.
- **ACK byte 0..1 is the sector just completed, not the next one.** The client
  matches it against its own counter and aborts on a mismatch.
- **One ACK per sector, only on the `0xFF` packet.** ACKing every packet
  desynchronises the client's counter.
- **The `0xFF` packet carries real firmware bytes**, followed by the 2 CRC bytes —
  it is not pure padding. Read the CRC from the end of the ATT payload, not a
  fixed offset.
- **The device must advertise a name.** The app's scanner skips unnamed devices.
  It does *not* filter on `0x8018`, though this firmware advertises it anyway.

## Design notes

**Why a separate OTA task.** The NimBLE host callback only copies each ATT payload
onto a queue. Everything else runs on `ble_ota` task. An indication cannot be
re-sent until the peer confirms the previous one, so the transmit path sometimes
has to sleep — doing that inside a host callback would deadlock the host, since
the confirmation arrives on that same task.

**`OTA_WITH_SEQUENTIAL_WRITES`.** `esp_ota_begin()` normally erases the whole
target partition up front, which would leave the client waiting a second or more
for its START ACK. Sequential mode erases as it writes instead.

**Rollback.** `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE` is on, so a new image boots
in `PENDING_VERIFY` and the bootloader reverts on the next reset unless it is
confirmed. `main.c` confirms immediately, which is right for a demo and wrong for
a product — move `esp_ota_mark_app_valid_cancel_rollback()` to after your app has
proven itself (radio up, sensors responding, server reachable).

## Tests

Both suites compile the real driver sources against small stubs and need no
hardware and no cross toolchain:

```bash
cd test && make test
```

**`host_test.c`** drives `ble_ota_proto.c` with a client that frames packets
exactly the way the Android app does. It checks the CRC against the standard
`"123456789"` → `0x31C3` vector, transfers images of 1 / 4096 / 20000 / 8192 /
65536 bytes at both 463-byte and 20-byte packet sizes, asserts the reassembled
image is byte-identical, validates every field of the ACK frames the client is
strict about, and exercises the failure paths (out-of-order sector, corrupt
sector CRC, corrupt command CRC, wrong command length, firmware before START).

**`periph_test.c`** runs `ads1256.c` and `mcp23017.c` against SPI/I2C/GPIO stubs
that record every transaction, which makes the command *sequences* testable off
the bench — the class of bug that otherwise needs a logic analyser to find. It
asserts SPI mode 1 and a non-zero `cs_ena_posttrans`; that `read_channel` emits
exactly WREG MUX → SYNC → WAKEUP → RDATA → 24-bit read, with CS held across the
t6 gap and the bus acquire/release balanced; that the t6 and t11 delays are
actually inserted; sign extension at both full-scale rails; the volts conversion
at gain 1 and 64; MUX encoding for all eight single-ended and four differential
inputs; that an over-limit SCLK and a bad register readback are both rejected.
On the MCP23017 side it checks the BANK-escape write lands on `0x05` first, the
A/B register pairing, that a single-pin write reads back OLAT rather than GPIO
and skips the bus entirely when the bit is already correct, and that `read_all`
is one transaction with port A in the low byte.

## Tuning

| Setting | Where | Note |
| --- | --- | --- |
| Device name | `CONFIG_BLE_OTA_DEVICE_NAME` | must be non-empty |
| Advertising window | `CONFIG_BLE_OTA_ADV_WINDOW_MS` | 60000; 0 advertises forever |
| Firmware revision | `CONFIG_BLE_OTA_FW_REVISION` | shown over DIS `0x2A26` |
| Queue depth | `CONFIG_BLE_OTA_PKT_QUEUE_DEPTH` | 24 is ample; the client never has more than one sector in flight |
| Preferred MTU | `CONFIG_BT_NIMBLE_ATT_PREFERRED_MTU` | keep ≥ 500 (NimBLE's ceiling is 527) |
| Host task stack | `CONFIG_BT_NIMBLE_HOST_TASK_STACK_SIZE` | 6144 here, up from the 4096 default |
| mbuf blocks | `CONFIG_BT_NIMBLE_MSYS_1_BLOCK_COUNT` | 24 on ESP32; raise further if writes drop under load |
| Notify period | `CONFIG_CUSTOM_SVC_NOTIFY_PERIOD_MS` | 1000 ms for the custom service's status counter |
| Peripheral pins | `Board Peripherals` menu | SPI/I2C pins, ADC rate and PGA, MCP23017 address |
| ADC sweep period | `CONFIG_BOARD_ADC_MONITOR_PERIOD_MS` | 1000; must exceed one full 16-channel sweep |

## References

- [BLE OTA service — ESP-IoT-Solution](https://docs.espressif.com/projects/esp-iot-solution/en/latest/bluetooth/ble_ota_svc.html)
- [ble_ota component + protocol tables](https://components.espressif.com/components/espressif/ble_ota/versions/0.1.17/examples/ble_ota?language=en)
- [ESP BLE OTA Android app](https://github.com/EspressifApps/esp-ble-ota-android/releases/tag/rc)
- [NimBLE host API — ESP-IDF v6.1](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32/api-reference/bluetooth/nimble/index.html)
- [bleprph example @ v6.1](https://github.com/espressif/esp-idf/blob/v6.1/examples/bluetooth/nimble/bleprph/main/main.c)
- [ADS1256 datasheet, SBAS288K](https://www.ti.com/lit/ds/symlink/ads1256.pdf)
- [MCP23017 datasheet, DS20001952](https://www.microchip.com/en-us/product/mcp23017)
- [SPI master API — ESP-IDF v6.1](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32/api-reference/peripherals/spi_master.html)
- [I2C API — ESP-IDF v6.1](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32/api-reference/peripherals/i2c.html)
