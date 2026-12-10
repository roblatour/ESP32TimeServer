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

list(APPEND MAIN_SOURCES "custom/webui/webui.cpp" "custom/webui/identity.cpp")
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
    APP_COPYRIGHT="Copyright Rob Latour, 2026"
    APP_LICENSE="MIT"
    APP_HOMEPAGE="https://github.com/roblatour/ESP32TimeServer"
    APP_BUILD_DATE="${BUILD_DATE}"
    APP_BUILD_TIME="${BUILD_TIME}"
    APP_GIT_SHA="${GIT_SHA}"
)
