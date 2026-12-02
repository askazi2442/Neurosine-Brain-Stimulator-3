#pragma once
#include <stdint.h>
#define portTICK_PERIOD_MS 1
void fake_vTaskDelay(uint32_t ticks);
#define vTaskDelay(ticks) fake_vTaskDelay((uint32_t)(ticks))
