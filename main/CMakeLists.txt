set(MAIN_SOURCES
        "main.cpp"
        "custom/app_metadata.cpp"
        "custom/health_check.cpp"
        "custom/determine_stack_sizes.cpp"
        "custom/gnss_receiver.cpp"
        "custom/gnss_uart.cpp"
        "custom/ntp_cache.c"
        "custom/ntp_auth.cpp"
        "custom/ptp_l2_auth.cpp"
        "custom/core/time_base.cpp"
        "custom/core/sync_state.cpp"
        "custom/core/system.cpp"
        "custom/core/board.cpp"
        "custom/timing/clock_model.cpp"
        "custom/timing/pps_capture.cpp"
        "custom/timing/pps_discipline.cpp"
        "custom/net/network_addresses.cpp"
        "custom/net/ethernet.cpp"
        "custom/net/ethernet_recovery.cpp"
        "custom/ntp/ntp_engine.cpp"
        "custom/ntp/ntp_socket_server.cpp"
        "custom/ptp/ptp_common.cpp"
        "custom/ptp/ptp_clock.cpp"
        "custom/ptp/ptp_servo.cpp"
        "custom/ptp/ptp_latency_calibration.cpp"
        "custom/ptp/ptp_l2_service.cpp"
        "custom/ptp/ptp_l3_udp_service.cpp"
        "custom/gnss/gnss_service.cpp"
        "custom/gnss/gnss_nvs.cpp"
        "custom/gnss/nmea.cpp"
        "custom/gnss/gnss_startup.cpp"
        "custom/gnss/gnss_time_sync.cpp"
        "custom/mqtt/mqtt_service.cpp"
        "custom/mqtt/mqtt_storage.cpp"
        "custom/mqtt/mqtt_report.cpp"
        "custom/ui/lcd.cpp"
        "custom/ui/status_display.cpp"
        "custom/app/startup.cpp"
        "custom/app/ote_service.cpp"
        "custom/app/health.cpp"
        "custom/app/runtime_config.cpp"
        "custom/app/webui_bridge.cpp"
)

set(MAIN_REQUIRES
        esp_eth
        esp_event
        esp_netif
        esp_http_server
        esp_https_server
        app_update
        bootloader_support
        mdns
        esp_hw_support
        esp_psram
        esp_timer
        nvs_flash
        driver
        esp_driver_mcpwm
        esp_driver_gpio
        esp_driver_uart
        esp_driver_ledc
        led_strip
        lwip
        mbedtls
        mqtt
)

list(APPEND MAIN_SOURCES "custom/webui/webui.cpp" "custom/webui/identity.cpp"
    "custom/webui/state.cpp" "custom/webui/validation.cpp" "custom/webui/auth.cpp" "custom/webui/storage.cpp"
    "custom/webui/http.cpp" "custom/webui/certificate.cpp" "custom/webui/settings_response.cpp"
    "custom/webui/settings_update.cpp" "custom/webui/live.cpp" "custom/webui/server.cpp" "custom/webui/serial_console.cpp")
set(MAIN_ASSETS "custom/webui/index.html" "custom/webui/style.css" "custom/webui/app.js"
    "custom/webui/favicon.svg"
    "${CMAKE_CURRENT_LIST_DIR}/../misc/WebUI.md")

if(IDF_TARGET STREQUAL "esp32p4")
    list(APPEND MAIN_REQUIRES fatfs sdmmc hd44780 pcf8574)
elseif(IDF_TARGET STREQUAL "esp32s31")
    list(APPEND MAIN_REQUIRES jef-sure__hd44780 fatfs sdmmc esp_driver_sdspi esp_driver_spi esp_driver_usb_serial_jtag)
endif()

list(APPEND MAIN_SOURCES "custom/native_ote.cpp")

idf_component_register(
    SRCS ${MAIN_SOURCES}
    INCLUDE_DIRS
        "."
    REQUIRES ${MAIN_REQUIRES}
    EMBED_TXTFILES ${MAIN_ASSETS}
)

# ---------------------------------------------------------------------------
# Embed custom metadata into the binary
# ---------------------------------------------------------------------------

# Build date/time
string(TIMESTAMP BUILD_DATE "%Y-%m-%d")
string(TIMESTAMP BUILD_TIME "%H:%M:%S")

# Git SHA (short)
execute_process(
    COMMAND git rev-parse --short HEAD
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_SHA
    OUTPUT_STRIP_TRAILING_WHITESPACE
)

# Metadata definitions injected into the main component
target_compile_definitions(${COMPONENT_TARGET} PRIVATE
    APP_PROJECT_NAME="${CMAKE_PROJECT_NAME}"
    APP_VERSION="${PROJECT_VER}"
    APP_COPYRIGHT="Copyright Rob Latour, 2027"
    APP_LICENSE="MIT"
    APP_HOMEPAGE="https://github.com/roblatour/ESP32TimeServer"
    APP_BUILD_DATE="${BUILD_DATE}"
    APP_BUILD_TIME="${BUILD_TIME}"
    APP_GIT_SHA="${GIT_SHA}"
)
