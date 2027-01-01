// C-mode host header for the C firmware sources.
#pragma once
#define pdTRUE 1
#define portMAX_DELAY 0xffffffffu
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m) ((void)(m))