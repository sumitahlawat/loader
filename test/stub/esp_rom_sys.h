#pragma once
#include <stdint.h>
/* Records the delays the driver asks for so tests can assert on them. */
void esp_rom_delay_us(uint32_t us);
