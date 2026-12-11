#pragma once
#include <stdint.h>
typedef void *SemaphoreHandle_t;
#define portMAX_DELAY 0xffffffffu
#define pdPASS 1
#define pdMS_TO_TICKS(x) (x)
inline SemaphoreHandle_t xSemaphoreCreateMutex() { return (void *)1; }
inline int xSemaphoreTake(SemaphoreHandle_t, uint32_t) { return 1; }
inline int xSemaphoreGive(SemaphoreHandle_t) { return 1; }
inline int xTaskCreate(void (*)(void *), const char *, int, void *, int, void *) { return pdPASS; }
inline void vTaskDelay(uint32_t) {}
