#pragma once
// Forced into every host compile (/FI). Maps GCC-only syntax to host equivalents and supplies the
// declarations ESP-IDF headers provide transitively on the firmware (the firmware build remains the
// authoritative include check).
#define _ALLOW_KEYWORD_MACROS
#define __attribute__(x)
#define asm(label)
#ifdef _MSC_VER
#pragma warning(disable : 4459) // parameter hides a settings constant; GCC does not warn
#pragma warning(disable : 5030) // [[gnu::noinline]]
#pragma warning(disable : 4996) // POSIX names
#pragma warning(disable : 4244 4267) // 64-bit host narrowing; size_t is 32-bit on the target
#pragma warning(disable : 4068) // GCC diagnostic pragmas
#pragma warning(disable : 4456) // local shadowing; not enabled in the firmware build
#pragma warning(disable : 4100) // unused parameters; the firmware builds with -Wno-unused-parameter
#pragma warning(disable : 4702) // unreachable code behind constexpr settings
#endif
#ifdef __cplusplus
#include <algorithm>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include "esp_bit_defs.h"
#include "sys/time.h"
#include <sys/stat.h>
#ifndef S_ISDIR
#define S_ISDIR(m) (((m) & _S_IFMT) == _S_IFDIR)
#define S_ISREG(m) (((m) & _S_IFMT) == _S_IFREG)
#endif
#include "unistd.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_system.h"
#include "esp_rom_sys.h"
#include "strings.h"
#include "stdlib_posix.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
// Tests replacing the C-linkage timer must see this declaration before their definition.
#include "esp_timer.h"
#endif




