#pragma once
#include <cstdint>
#include "esp_app_desc.h"
#define ESP_IMAGE_HEADER_MAGIC 0xE9
#define ESP_IMAGE_MAX_SEGMENTS 16
typedef enum { ESP_CHIP_ID_ESP32P4 = 0x0012, ESP_CHIP_ID_INVALID = 0xFFFF } esp_chip_id_t;
#pragma pack(push, 1)
typedef struct
{
    uint8_t magic;
    uint8_t segment_count;
    uint8_t spi_mode;
    uint8_t spi_speed : 4;
    uint8_t spi_size : 4;
    uint32_t entry_addr;
    uint8_t wp_pin;
    uint8_t spi_pin_drv[3];
    esp_chip_id_t chip_id;
    uint8_t min_chip_rev;
    uint16_t min_chip_rev_full;
    uint16_t max_chip_rev_full;
    uint8_t reserved[4];
    uint8_t hash_appended;
} esp_image_header_t;
#pragma pack(pop)
typedef struct
{
    uint32_t load_addr;
    uint32_t data_len;
} esp_image_segment_header_t;
typedef enum { ESP_IMAGE_BOOTLOADER, ESP_IMAGE_APPLICATION } esp_image_type;
