# Host-side unit tests. These compile the real driver sources against small
# stubs for FreeRTOS and the ESP-IDF peripheral APIs, so no hardware and no
# toolchain beyond a host compiler are needed.
#
#   make test
CFLAGS ?= -std=c11 -Wall -Wextra -g -O1 -I../main -Istub
LDLIBS ?= -lm

BINARIES = host_test periph_test

all: $(BINARIES)

# BLE OTA protocol engine.
host_test: host_test.c ../main/ble_ota_proto.c
	$(CC) $(CFLAGS) -o $@ $^

# ADS1256 and MCP23017 drivers.
periph_test: periph_test.c ../main/ads1256.c ../main/mcp23017.c
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

.PHONY: all test clean
test: $(BINARIES)
	./host_test
	./periph_test

clean:
	rm -f $(BINARIES)
