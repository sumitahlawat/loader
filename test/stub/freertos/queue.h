#pragma once
#include "FreeRTOS.h"
typedef void *QueueHandle_t;
QueueHandle_t xQueueCreate(unsigned n, unsigned sz);
BaseType_t xQueueSend(QueueHandle_t q, const void *item, uint32_t w);
BaseType_t xQueueReceive(QueueHandle_t q, void *item, uint32_t w);
void vQueueDelete(QueueHandle_t q);
