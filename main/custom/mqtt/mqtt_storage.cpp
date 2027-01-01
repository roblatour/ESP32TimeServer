// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// MQTT report queue storage in RAM and on the TF card.
#include "custom/mqtt/mqtt_storage.h"
#include "ESP32TimeServerSettings.h"
#include "sdkconfig.h"
#include "custom/core/system.h"
#include "custom/core/time_base.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/net/network_addresses.h"
#include <dirent.h>
#if TIME_SERVER_BOARD_HAS_TF_CARD
#include "esp_vfs_fat.h"
#endif
#if TIME_SERVER_BOARD_HAS_TF_CARD
#if CONFIG_IDF_TARGET_ESP32P4
#include "driver/sdmmc_host.h"
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#elif CONFIG_IDF_TARGET_ESP32S31
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#endif
#include "sdmmc_cmd.h"
#endif
#include "esp_log.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

// Reports queued on a TF card by earlier firmware could be up to about 46 KB; still accept them.
static constexpr size_t MQTT_TF_REPORT_READ_LIMIT = MQTT_REPORT_BUFFER_SIZE > 48 * 1024 ? MQTT_REPORT_BUFFER_SIZE : 48 * 1024;

static constexpr char TF_MOUNT_POINT[] = "/tfcard";

mqtt_ram_queue_t *s_mqtt_ram_queue = nullptr;

static bool s_mqtt_ram_queue_allocation_attempted = false;

std::atomic<int> s_mqtt_queue_fallback_status{0};

std::atomic<size_t> s_mqtt_queued_messages_count{0};

uint32_t s_mqtt_queued_messages_discarded = 0;

std::atomic<bool> s_tf_queue_available{false};

#if TIME_SERVER_BOARD_HAS_TF_CARD
static sdmmc_card_t *s_tf_card = nullptr;

#endif
static uint64_t s_tf_queue_next_sequence = 0;

// Startup precedes the MQTT task; runtime callers hold s_mqtt_report_mutex.
void *mqtt_allocate_queue_storage(size_t bytes)
{
#if CONFIG_HEAP_ABORT_WHEN_ALLOCATION_FAILS
    // A concurrent allocation could exhaust the heap after the checks below.
    (void)bytes;
    return nullptr;
#else
    constexpr uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    constexpr size_t reserve = 64 * 1024;
    constexpr size_t minimum_block = 16 * 1024;
    void *storage = nullptr;
    const size_t available = heap_caps_get_free_size(caps);
    if (available >= reserve && bytes <= available - reserve &&
        heap_caps_get_largest_free_block(caps) >= bytes)
        storage = heap_caps_malloc(bytes, caps);
    if (storage != nullptr &&
        (heap_caps_get_free_size(caps) < reserve || heap_caps_get_largest_free_block(caps) < minimum_block))
    {
        heap_caps_free(storage);
        storage = nullptr;
    }
    return storage;
#endif
}

bool mqtt_allocate_ram_queue()
{
    if (s_mqtt_settings.qos == 0 || s_mqtt_ram_queue_allocation_attempted)
        return s_mqtt_ram_queue != nullptr;
    s_mqtt_ram_queue_allocation_attempted = true;
    void *storage = mqtt_allocate_queue_storage(sizeof(mqtt_ram_queue_t));
    if (storage == nullptr)
    {
        TIMING_LOGE(TAG, "MQTT RAM queue allocation refused or failed; queuing disabled to preserve service heap");
        return false;
    }
    s_mqtt_ram_queue = new (storage) mqtt_ram_queue_t();
    TIMING_LOGI(TAG, "MQTT RAM queue allocated (%u bytes)", static_cast<unsigned>(sizeof(mqtt_ram_queue_t)));
    return true;
}

void mqtt_fallback_from_tf()
{
    s_tf_queue_available.store(false);
    // Card backlog is left intact for the next boot, not counted as RAM backlog.
    s_mqtt_queued_messages_count.store(0);
    TIMING_LOGW(TAG, "TF MQTT queue failed; attempting RAM fallback");
    s_mqtt_queue_fallback_status.store(mqtt_allocate_ram_queue() ? 16 : 17);
}

bool mqtt_tf_queue_files(mqtt_tf_queue_snapshot_t &files)
{
    files = {};
    DIR *directory = opendir(TF_QUEUE_DIRECTORY);
    if (directory == nullptr)
        return false;

    dirent *entry = nullptr;
    errno = 0;
    while ((entry = readdir(directory)) != nullptr)
    {
        unsigned long high = 0;
        unsigned long low = 0;
        if (strlen(entry->d_name) == 12 && sscanf(entry->d_name, "R%7lX.%3lX", &high, &low) == 2)
        {
            char path[128];
            snprintf(path, sizeof(path), "%s/%.12s", TF_QUEUE_DIRECTORY, entry->d_name);
            if (files.count == 0 || strcmp(path, files.oldest_path) < 0)
                memcpy(files.oldest_path, path, strlen(path) + 1);
            ++files.count;
            const uint64_t next = (static_cast<uint64_t>(high) << 12) + low + 1;
            if (next > files.next_sequence)
                files.next_sequence = next;
        }
        errno = 0;
    }
    const bool read_ok = errno == 0;
    return closedir(directory) == 0 && read_ok;
}

static bool mqtt_tf_refresh_queue_count()
{
    mqtt_tf_queue_snapshot_t files;
    if (!mqtt_tf_queue_files(files))
        return false;
    s_mqtt_queued_messages_count.store(files.count);
    return true;
}

static bool mqtt_tf_write_report(const char *payload)
{
    char path[128] = "";
    char temporary_path[128] = "";
    uint64_t sequence = s_tf_queue_next_sequence++;
    unsigned long high = static_cast<unsigned long>(sequence >> 12);
    unsigned long low = static_cast<unsigned long>(sequence & 0xFFF);
    snprintf(path, sizeof(path), "%s/R%07lX.%03lX", TF_QUEUE_DIRECTORY, high, low);
    snprintf(temporary_path, sizeof(temporary_path), "%s/R%07lX.TMP", TF_QUEUE_DIRECTORY, high);
    FILE *file = fopen(temporary_path, "wb");
    if (file == nullptr)
        return false;

    const size_t length = strlen(payload);
    bool written = fwrite(payload, 1, length, file) == length && fflush(file) == 0 && fsync(fileno(file)) == 0;
    const int close_result = fclose(file);
    written = written && close_result == 0;
    if (!written || rename(temporary_path, path) != 0)
    {
        const int error = errno;
        unlink(temporary_path);
        errno = error;
        return false;
    }
    return mqtt_tf_refresh_queue_count();
}

// Callers hold s_mqtt_report_mutex.
bool mqtt_enqueue_report(const char *payload)
{
    if (s_mqtt_settings.qos == 0)
        return false;

    if (s_tf_queue_available.load())
    {
        unsigned trimmed = 0;
        while (true)
        {
            if (mqtt_tf_write_report(payload))
                return true;
            mqtt_tf_queue_snapshot_t files;
            // Only a full card justifies discarding backlog. Bound work on a failing reader.
            if (errno != ENOSPC || trimmed >= 16 || !mqtt_tf_queue_files(files) ||
                files.count == 0 || unlink(files.oldest_path) != 0)
            {
                mqtt_fallback_from_tf();
                break;
            }
            ++trimmed;
            s_mqtt_queued_messages_discarded++;
        }
    }

    const bool queued = s_mqtt_ram_queue != nullptr &&
                        s_mqtt_ram_queue->push(payload, strlen(payload), s_mqtt_queued_messages_discarded);
    if (!queued)
        s_mqtt_queued_messages_discarded++;
    s_mqtt_queued_messages_count.store(s_mqtt_ram_queue != nullptr ? s_mqtt_ram_queue->count() : 0);
    return queued;
}

static bool mqtt_publish_queued_report(const char *payload, size_t length)
{
    if (!mqtt_policy_current())
        return false;
    if (s_mqtt_settings.qos != 2)
        return mqtt_publish_report(payload, length);

    s_mqtt_restart_publish_id.store(-1);
    s_mqtt_restart_publish_completed.store(false);
    int message_id = esp_mqtt_client_publish(s_mqtt_client, s_mqtt_report_topic, payload, static_cast<int>(length), s_mqtt_settings.qos, s_mqtt_report_retain);
    if (message_id < 0)
        return false;

    s_mqtt_restart_publish_id.store(message_id);
    TickType_t wait_started = xTaskGetTickCount();
    while (!s_mqtt_restart_publish_completed.load() && s_mqtt_connected.load() &&
           (xTaskGetTickCount() - wait_started) < pdMS_TO_TICKS(MQTT_RESTART_PUBLISH_TIMEOUT_MS))
        vTaskDelay(pdMS_TO_TICKS(10));
    bool published = s_mqtt_restart_publish_completed.load();
    s_mqtt_restart_publish_id.store(-1);
    return published;
}

// Callers hold s_mqtt_report_mutex.
void mqtt_send_queued_messages()
{
    if (!mqttEnabled || s_mqtt_settings.qos == 0 || !s_mqtt_connected.load() || s_mqtt_queued_messages_count.load() == 0)
        return;

    if (!s_tf_queue_available.load())
    {
        const char *queued = nullptr;
        size_t length = 0;
        if (s_mqtt_ram_queue != nullptr && s_mqtt_ram_queue->front(queued, length) && mqtt_publish_queued_report(queued, length))
        {
            if (debugEnabled)
            {
                ESP_LOGI(TAG, "Published queued message (RAM): %.*s", static_cast<int>(length < 200 ? length : 200), queued);
            }
            s_mqtt_ram_queue->pop();
            s_mqtt_queued_messages_count.store(s_mqtt_ram_queue->count());
        }
        return;
    }

    mqtt_tf_queue_snapshot_t files;
    if (!mqtt_tf_queue_files(files))
    {
        mqtt_fallback_from_tf();
        return;
    }
    if (files.count == 0)
    {
        s_mqtt_queued_messages_count.store(0);
        return;
    }

    FILE *file = fopen(files.oldest_path, "rb");
    if (file == nullptr)
    {
        mqtt_fallback_from_tf();
        return;
    }
    if (fseek(file, 0, SEEK_END) != 0)
    {
        fclose(file);
        mqtt_fallback_from_tf();
        return;
    }
    const long file_length = ftell(file);
    if (file_length < 0 || fseek(file, 0, SEEK_SET) != 0)
    {
        fclose(file);
        mqtt_fallback_from_tf();
        return;
    }
    const size_t length = static_cast<size_t>(file_length);
    if (length > MQTT_TF_REPORT_READ_LIMIT)
    {
        const int close_result = fclose(file);
        ++s_mqtt_queued_messages_discarded;
        TIMING_LOGW(TAG, "MQTT queued report exceeds the report size limit; discarding it");
        if (close_result != 0 || unlink(files.oldest_path) != 0 || !mqtt_tf_refresh_queue_count())
            mqtt_fallback_from_tf();
        return;
    }
    char *payload = static_cast<char *>(mqtt_allocate_queue_storage(length + 1));
    if (payload == nullptr)
    {
        TIMING_LOGW(TAG, "Insufficient safe heap to read legacy TF MQTT report; leaving it queued");
        if (fclose(file) != 0)
            mqtt_fallback_from_tf();
        return;
    }
    const bool read_ok = fread(payload, 1, length, file) == length && ferror(file) == 0;
    const int close_result = fclose(file);
    payload[length] = '\0';
    if (!read_ok || close_result != 0)
    {
        heap_caps_free(payload);
        mqtt_fallback_from_tf();
        return;
    }
    else if (mqtt_publish_queued_report(payload, length))
    {
        if (debugEnabled)
        {
            ESP_LOGW(TAG, "Published queued message (TF): %.200s", payload);
        }
        if (unlink(files.oldest_path) != 0 || !mqtt_tf_refresh_queue_count())
        {
            heap_caps_free(payload);
            mqtt_fallback_from_tf();
            return;
        }
    }
    heap_caps_free(payload);
}

#if TIME_SERVER_BOARD_HAS_TF_CARD
static void setup_mqtt_tf_card_storage()
{

    esp_vfs_fat_mount_config_t mount_config{};
    mount_config.format_if_mount_failed = false;
    mount_config.max_files = 4;
    mount_config.allocation_unit_size = 16 * 1024;

#if CONFIG_IDF_TARGET_ESP32P4
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    sd_pwr_ctrl_ldo_config_t ldo_config{};
    ldo_config.ldo_chan_id = 4;
    sd_pwr_ctrl_handle_t power_control = nullptr;
    esp_err_t result = sd_pwr_ctrl_new_on_chip_ldo(&ldo_config, &power_control);
    if (result != ESP_OK)
    {
        if (debugEnabled)
        {
            ESP_LOGW(TAG, "Unable to enable TF card power: %s. Queued MQTT messages will be stored in ram.", esp_err_to_name(result));
        }
        return;
    }
    host.pwr_ctrl_handle = power_control;
    auto cleanup_tf_host = [&power_control]()
    {
        if (power_control != nullptr)
        {
            sd_pwr_ctrl_del_on_chip_ldo(power_control);
            power_control = nullptr;
        }
    };

    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 4;
    slot.clk = static_cast<gpio_num_t>(TFCardClockPin);
    slot.cmd = static_cast<gpio_num_t>(TFCardCommandPin);
    slot.d0 = static_cast<gpio_num_t>(TFCardData0Pin);
    slot.d1 = static_cast<gpio_num_t>(TFCardData1Pin);
    slot.d2 = static_cast<gpio_num_t>(TFCardData2Pin);
    slot.d3 = static_cast<gpio_num_t>(TFCardData3Pin);
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
    result = esp_vfs_fat_sdmmc_mount(TF_MOUNT_POINT, &host, &slot, &mount_config, &s_tf_card);
#elif CONFIG_IDF_TARGET_ESP32S31
    static_assert(TFCardSPIFrequencyKHz >= 400 && TFCardSPIFrequencyKHz <= 20000,
                  "TFCardSPIFrequencyKHz must be between 400 and 20000");
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.max_freq_khz = TFCardSPIFrequencyKHz;
    const spi_host_device_t spi_host = static_cast<spi_host_device_t>(host.slot);
    spi_bus_config_t bus_config{};
    bus_config.mosi_io_num = TFCardMOSIPin;
    bus_config.miso_io_num = TFCardMISOPin;
    bus_config.sclk_io_num = TFCardClockPin;
    bus_config.quadwp_io_num = -1;
    bus_config.quadhd_io_num = -1;
    bus_config.data4_io_num = -1;
    bus_config.data5_io_num = -1;
    bus_config.data6_io_num = -1;
    bus_config.data7_io_num = -1;
    bus_config.max_transfer_sz = 4000;
    esp_err_t result = spi_bus_initialize(spi_host, &bus_config, SDSPI_DEFAULT_DMA);
    if (result != ESP_OK)
    {
        TIMING_LOGW(TAG, "Unable to initialize TF SPI bus: %s. Queued MQTT messages will be stored in ram.", esp_err_to_name(result));
        return;
    }
    auto cleanup_tf_host = [spi_host]()
    {
        const esp_err_t cleanup_result = spi_bus_free(spi_host);
        if (cleanup_result != ESP_OK)
            TIMING_LOGW(TAG, "Unable to release TF SPI bus: %s", esp_err_to_name(cleanup_result));
    };
    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot.host_id = spi_host;
    slot.gpio_cs = static_cast<gpio_num_t>(TFCardChipSelectPin);
    result = esp_vfs_fat_sdspi_mount(TF_MOUNT_POINT, &host, &slot, &mount_config, &s_tf_card);
#endif
    if (result != ESP_OK)
    {
        if (debugEnabled)
        {
            ESP_LOGW(TAG, "TF card unavailable: %s. Queued MQTT messages will be stored in ram.", esp_err_to_name(result));
        }
        cleanup_tf_host();
        return;
    }

    FATFS *filesystem = nullptr;
    DWORD free_clusters = 0;
    if (f_getfree("0:", &free_clusters, &filesystem) != FR_OK || filesystem == nullptr || filesystem->fs_type != FS_FAT32)
    {
        if (debugEnabled)
        {
            ESP_LOGW(TAG, "TF card is not FAT32. Queued MQTT messages will be stored in ram.");
        }
        esp_vfs_fat_sdcard_unmount(TF_MOUNT_POINT, s_tf_card);
        s_tf_card = nullptr;
        cleanup_tf_host();
        return;
    }

    mqtt_log_tf_directory(TF_MOUNT_POINT);
    bool queue_directory_created = mkdir(TF_QUEUE_DIRECTORY, 0775) == 0;
    if (!queue_directory_created && errno != EEXIST)
    {
        if (debugEnabled)
        {
            ESP_LOGW(TAG, "Unable to create TF MQTT queue directory. Queued MQTT messages will be stored in ram.");
        }
        esp_vfs_fat_sdcard_unmount(TF_MOUNT_POINT, s_tf_card);
        s_tf_card = nullptr;
        cleanup_tf_host();
        return;
    }
    if (debugEnabled)
    {
        if (queue_directory_created)
            ESP_LOGI(TAG, "%s", TF_QUEUE_DIRECTORY);
    }

    char probe_path[128] = "";
    snprintf(probe_path, sizeof(probe_path), "%s/PROBE.TMP", TF_QUEUE_DIRECTORY);
    FILE *probe = fopen(probe_path, "wb+");
    char probe_value = 0;
    bool usable = probe != nullptr && fwrite("T", 1, 1, probe) == 1 && fflush(probe) == 0 &&
                  fsync(fileno(probe)) == 0 && fseek(probe, 0, SEEK_SET) == 0 &&
                  fread(&probe_value, 1, 1, probe) == 1 && probe_value == 'T';
    if (probe != nullptr)
    {
        const int close_result = fclose(probe);
        usable = usable && close_result == 0;
    }
    const int remove_result = unlink(probe_path);
    usable = usable && remove_result == 0;
    if (!usable)
    {
        if (debugEnabled)
        {
            ESP_LOGW(TAG, "TF card read/write verification failed. Queued MQTT messages will be stored in ram.");
        }
        esp_vfs_fat_sdcard_unmount(TF_MOUNT_POINT, s_tf_card);
        s_tf_card = nullptr;
        cleanup_tf_host();
        return;
    }

    mqtt_tf_queue_snapshot_t files;
    if (!mqtt_tf_queue_files(files))
    {
        TIMING_LOGW(TAG, "Unable to read TF MQTT queue directory");
        esp_vfs_fat_sdcard_unmount(TF_MOUNT_POINT, s_tf_card);
        s_tf_card = nullptr;
        cleanup_tf_host();
        return;
    }
    s_tf_queue_next_sequence = files.next_sequence;
    s_mqtt_queued_messages_count.store(files.count);
    s_tf_queue_available.store(true);
    if (debugEnabled)
    {
        ESP_LOGI(TAG, "TF card MQTT queue enabled");
        if (files.count == 0)
            ESP_LOGI(TAG, "No queued messages found");
    }
}

#endif
static void setup_mqtt_tf_storage()
{
#if TIME_SERVER_BOARD_HAS_TF_CARD
    if (mqttUseTFCard)
    {
        setup_mqtt_tf_card_storage();
        return;
    }
#endif
    if (s_mqtt_settings.qos > 0)
        TIMING_LOGI(TAG, "TF card support is disabled; MQTT reports use the RAM queue.");
}

void setup_mqtt_tf_queue()
{
    mqtt_runtime_snapshot(s_mqtt_settings);
    if (L2_ONLY)
        return;
    setup_mqtt_tf_storage();
    if (s_mqtt_settings.qos > 0)
    {
        // [Q]/[q] are reserved for a TF card that fails during operation; startup unavailability only logs.
        if (!s_tf_queue_available.load())
            mqtt_allocate_ram_queue();
    }
}
