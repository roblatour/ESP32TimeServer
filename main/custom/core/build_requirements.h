// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Build-time configuration requirements for the firmware. Included once, by main.cpp.
#pragma once

#include "sdkconfig.h"
#include "soc/soc_caps.h"
#include "lwip/opt.h"

#if !CONFIG_ETH_TRANSMIT_MUTEX
// All time services are built in and selected at startup, so the PTP transmit-timestamp requirement always applies.
#error "PTP requires CONFIG_ETH_TRANSMIT_MUTEX for per-frame TX timestamps"
#endif
#if !SOC_EMAC_IEEE1588V2_SUPPORTED || !SOC_MCPWM_SUPPORTED
#error "ESP32TimeServer requires EMAC hardware timestamps and MCPWM capture"
#endif
#if CONFIG_ESP_CONSOLE_UART && CONFIG_ESP_CONSOLE_UART_NUM == 1
#error "The console cannot use UART1 because it is reserved for GNSS"
#endif
#if CONFIG_SPIRAM && !CONFIG_SPIRAM_BOOT_INIT && (!CONFIG_SPIRAM_BOOT_HW_INIT || !CONFIG_SPIRAM_PRE_CONFIGURE_MEMORY_PROTECTION)
#error "Delayed PSRAM initialization requires CONFIG_SPIRAM_BOOT_HW_INIT and CONFIG_SPIRAM_PRE_CONFIGURE_MEMORY_PROTECTION"
#endif
#if !LWIP_IGMP || !LWIP_IPV6_MLD
#error "PTP L3 UDP Multicast requires lwIP IGMP and IPv6 MLD multicast membership support"
#endif
