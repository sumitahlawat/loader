#pragma once
#include <stdint.h>
#include <stddef.h>
#define pdTRUE  1
#define pdFALSE 0
#define pdPASS  1
#define pdMS_TO_TICKS(x) (x)
#define portMAX_DELAY 0xFFFFFFFFu
#define portYIELD_FROM_ISR(...) do {} while (0)
typedef int BaseType_t;
void vTaskDelay(uint32_t t);
