#pragma once
#include <cstddef>
#include <cstdint>
#include "sdkconfig.h"
#include "esp_attr.h"
typedef uint32_t TickType_t;
typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef uint32_t StackType_t;
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define pdFAIL 0
#define portMAX_DELAY ((TickType_t)0xffffffffUL)
#define configTICK_RATE_HZ 1000
#define portTICK_PERIOD_MS ((TickType_t)1000 / configTICK_RATE_HZ)
#define pdMS_TO_TICKS(ms) ((TickType_t)(((TickType_t)(ms) * (TickType_t)configTICK_RATE_HZ) / (TickType_t)1000U))
#define pdTICKS_TO_MS(ticks) ((TickType_t)(((uint64_t)(ticks) * 1000U) / configTICK_RATE_HZ))
#define tskNO_AFFINITY 0x7FFFFFFF
#define configMAX_PRIORITIES 25
#define tskIDLE_PRIORITY 0
#define portNUM_PROCESSORS 2
#define configNUMBER_OF_CORES 2
#define configNUM_CORES configNUMBER_OF_CORES
BaseType_t xPortGetCoreID(void);
#define portTRY_ENTER_CRITICAL(mux, timeout) ((void)(mux), (void)(timeout), pdTRUE)
typedef struct { int owner; } portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED {0}
#define portENTER_CRITICAL(mux) ((void)(mux))
#define portEXIT_CRITICAL(mux) ((void)(mux))
#define portENTER_CRITICAL_ISR(mux) ((void)(mux))
#define portEXIT_CRITICAL_ISR(mux) ((void)(mux))
#define taskENTER_CRITICAL(mux) ((void)(mux))
#define taskEXIT_CRITICAL(mux) ((void)(mux))
#define taskENTER_CRITICAL_ISR(mux) ((void)(mux))
#define taskEXIT_CRITICAL_ISR(mux) ((void)(mux))
#define portYIELD_FROM_ISR(...) ((void)0)
#define portYIELD_FROM_ISR_ARG(x) ((void)(x))


