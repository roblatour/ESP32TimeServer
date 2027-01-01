#pragma once
#include "esp_app_format.h"
#include "esp_err.h"
esp_err_t bootloader_common_check_chip_validity(const esp_image_header_t *img_hdr, esp_image_type type);
