// C-mode host header for the C firmware sources: a single-threaded host needs no real mutex.
#pragma once
typedef void *SemaphoreHandle_t;
static inline SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (void *)1; }
static inline int xSemaphoreTake(SemaphoreHandle_t m, unsigned int t) { (void)m; (void)t; return 1; }
static inline void xSemaphoreGive(SemaphoreHandle_t m) { (void)m; }
static inline void vSemaphoreDelete(SemaphoreHandle_t m) { (void)m; }