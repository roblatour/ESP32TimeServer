// Exercises the real TF card MQTT queue setup in main/custom/mqtt/mqtt_storage.cpp for every QoS with the TF card
// enabled and disabled. The card, its host and the file system are faked.
#include <atomic>
#include <cassert>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <dirent.h>
#include <unistd.h>
#include "esp_heap_caps.h"
#include "esp_log.h"

struct log_entry_t
{
    esp_log_level_t level;
    std::string format;
};
static std::vector<log_entry_t> logs;
void esp_log_write(esp_log_level_t level, const char *, const char *format, ...) { logs.push_back({level, format}); }
[[maybe_unused]] static size_t logs_at(esp_log_level_t level)
{
    size_t count = 0;
    for (const auto &entry : logs)
        count += entry.level == level;
    return count;
}
static size_t logs_starting(const char *prefix)
{
    size_t count = 0;
    for (const auto &entry : logs)
        count += entry.format.rfind(prefix, 0) == 0;
    return count;
}

static unsigned allocations = 0;
static bool allocation_ok = true;
size_t heap_caps_get_free_size(uint32_t) { return 1024 * 1024; }
size_t heap_caps_get_largest_free_block(uint32_t) { return 512 * 1024; }
void *heap_caps_malloc(size_t bytes, uint32_t)
{
    ++allocations;
    return allocation_ok ? std::malloc(bytes) : nullptr;
}
void heap_caps_free(void *storage) { std::free(storage); }

enum class failure_t
{
    none,
    initialize,
    mount,
    free_clusters,
    fat_type,
    directory,
    probe_open,
    probe_write,
    probe_read
};
static failure_t failure = failure_t::none;

struct host_dir
{
};
static DIR queue_directory;
static size_t directory_index = 0;
DIR *opendir(const char *path)
{
    assert(std::strcmp(path, "/tfcard/Queue") == 0);
    directory_index = 0;
    return &queue_directory;
}
dirent *readdir(DIR *)
{
    static const char *const names[] = {"R0000001.002", "R0000000.001"};
    static dirent entry;
    if (directory_index >= std::size(names))
        return nullptr;
    std::snprintf(entry.d_name, sizeof(entry.d_name), "%s", names[directory_index++]);
    return &entry;
}
int closedir(DIR *) { return 0; }
int fsync(int) { return 0; }
static FILE *test_fopen(const char *path, const char *mode)
{
    assert(std::strcmp(path, "/tfcard/Queue/PROBE.TMP") == 0 && std::strcmp(mode, "wb+") == 0);
    if (failure == failure_t::probe_open)
        return nullptr;
    FILE *file = std::tmpfile();
    assert(file != nullptr);
    return file;
}
static size_t test_fwrite(const void *data, size_t size, size_t count, FILE *file)
{
    return failure == failure_t::probe_write ? 0 : std::fwrite(data, size, count, file);
}
static size_t test_fread(void *data, size_t size, size_t count, FILE *file)
{
    return failure == failure_t::probe_read ? 0 : std::fread(data, size, count, file);
}
static int test_unlink(const char *path)
{
    assert(std::strcmp(path, "/tfcard/Queue/PROBE.TMP") == 0);
    return 0;
}
static int test_fileno(FILE *) { return 1; }
#define fopen test_fopen
#define fwrite test_fwrite
#define fread test_fread
#define unlink test_unlink
#define fileno test_fileno
#include "custom/mqtt/mqtt_storage.cpp"
#undef fopen
#undef fwrite
#undef fread
#undef unlink
#undef fileno

static uint8_t s_test_qos = 0;
bool mqtt_runtime_snapshot(mqtt_runtime::Settings &out)
{
    out.qos = s_test_qos;
    return true;
}

#if TIME_SERVER_BOARD_HAS_TF_CARD
static unsigned initializations = 0, releases = 0, mounts = 0, unmounts = 0;
static bool host_active = false, card_mounted = false;
static sdmmc_card_t card;

static esp_err_t mount_card(const char *path, const sdmmc_host_t *host,
                            const esp_vfs_fat_mount_config_t *config, sdmmc_card_t **output)
{
    assert(host_active && host != nullptr && !card_mounted);
    assert(std::strcmp(path, TF_MOUNT_POINT) == 0);
    assert(!config->format_if_mount_failed && config->max_files == 4 &&
           config->allocation_unit_size == 16 * 1024);
    ++mounts;
    if (failure == failure_t::mount)
        return ESP_FAIL;
    card_mounted = true;
    *output = &card;
    return ESP_OK;
}

#if CONFIG_IDF_TARGET_ESP32P4
static int host_token = 0;
static sd_pwr_ctrl_handle_t power_handle() { return reinterpret_cast<sd_pwr_ctrl_handle_t>(&host_token); }
esp_err_t sd_pwr_ctrl_new_on_chip_ldo(const sd_pwr_ctrl_ldo_config_t *config, sd_pwr_ctrl_handle_t *output)
{
    assert(config->ldo_chan_id == 4);
    ++initializations;
    if (failure == failure_t::initialize)
        return ESP_FAIL;
    host_active = true;
    *output = power_handle();
    return ESP_OK;
}
esp_err_t sd_pwr_ctrl_del_on_chip_ldo(sd_pwr_ctrl_handle_t handle)
{
    assert(handle == power_handle() && host_active && !card_mounted);
    host_active = false;
    ++releases;
    return ESP_OK;
}
esp_err_t esp_vfs_fat_sdmmc_mount(const char *path, const sdmmc_host_t *host, const void *slot_config,
                                  const esp_vfs_fat_mount_config_t *config, sdmmc_card_t **output)
{
    const auto *slot = static_cast<const sdmmc_slot_config_t *>(slot_config);
    assert(host->slot == SDMMC_HOST_SLOT_1 && host->pwr_ctrl_handle == power_handle());
    assert(slot->width == 4 && slot->clk == TFCardClockPin && slot->cmd == TFCardCommandPin &&
           slot->d0 == TFCardData0Pin && slot->d1 == TFCardData1Pin && slot->d2 == TFCardData2Pin &&
           slot->d3 == TFCardData3Pin);
    assert(slot->flags == SDMMC_SLOT_FLAG_INTERNAL_PULLUP);
    return mount_card(path, host, config, output);
}
#else
esp_err_t spi_bus_initialize(spi_host_device_t host, const spi_bus_config_t *config, spi_dma_chan_t dma)
{
    assert(host == SPI2_HOST && dma == SDSPI_DEFAULT_DMA);
    assert(config->mosi_io_num == TFCardMOSIPin && config->miso_io_num == TFCardMISOPin &&
           config->sclk_io_num == TFCardClockPin);
    assert(config->quadwp_io_num == -1 && config->quadhd_io_num == -1 &&
           config->data4_io_num == -1 && config->data5_io_num == -1 &&
           config->data6_io_num == -1 && config->data7_io_num == -1);
    assert(config->max_transfer_sz == 4000);
    ++initializations;
    if (failure == failure_t::initialize)
        return ESP_FAIL;
    host_active = true;
    return ESP_OK;
}
esp_err_t spi_bus_free(spi_host_device_t host)
{
    assert(host == SPI2_HOST && host_active && !card_mounted);
    host_active = false;
    ++releases;
    return ESP_OK;
}
esp_err_t esp_vfs_fat_sdspi_mount(const char *path, const sdmmc_host_t *host, const sdspi_device_config_t *slot,
                                  const esp_vfs_fat_mount_config_t *config, sdmmc_card_t **output)
{
    assert(host->slot == SPI2_HOST && host->max_freq_khz == TFCardSPIFrequencyKHz &&
           host->pwr_ctrl_handle == nullptr);
    assert(slot->host_id == SPI2_HOST && slot->gpio_cs == TFCardChipSelectPin);
    return mount_card(path, host, config, output);
}
#endif

esp_err_t esp_vfs_fat_sdcard_unmount(const char *path, sdmmc_card_t *mounted)
{
    assert(std::strcmp(path, TF_MOUNT_POINT) == 0 && mounted == &card);
    assert(host_active && card_mounted);
    card_mounted = false;
    ++unmounts;
    return ESP_OK;
}
static FATFS test_filesystem;
FRESULT f_getfree(const char *drive, DWORD *free_clusters, FATFS **output)
{
    assert(std::strcmp(drive, "0:") == 0);
    *free_clusters = 10;
    *output = &test_filesystem;
    test_filesystem.fs_type = failure == failure_t::fat_type ? FS_FAT16 : FS_FAT32;
    return failure == failure_t::free_clusters ? ESP_FAIL : FR_OK;
}
void mqtt_log_tf_directory(const char *path) { assert(std::strcmp(path, TF_MOUNT_POINT) == 0); }
int mkdir(const char *path, int)
{
    assert(std::strcmp(path, TF_QUEUE_DIRECTORY) == 0);
    errno = failure == failure_t::directory ? EACCES : EEXIST;
    return -1;
}
#endif

static void reset_ram_queue()
{
    if (s_mqtt_ram_queue != nullptr)
    {
        s_mqtt_ram_queue->~mqtt_ram_queue_t();
        heap_caps_free(s_mqtt_ram_queue);
    }
    s_mqtt_ram_queue = nullptr;
    s_mqtt_ram_queue_allocation_attempted = false;
    allocations = 0;
}

static void check_setup(uint8_t qos, bool use_tf)
{
    s_test_qos = qos;
    mqttUseTFCard = use_tf;
#if TIME_SERVER_BOARD_HAS_TF_CARD
    if (use_tf)
    {
        for (const failure_t injected : {failure_t::initialize, failure_t::mount, failure_t::free_clusters,
                                         failure_t::fat_type, failure_t::directory, failure_t::probe_open,
                                         failure_t::probe_write, failure_t::probe_read, failure_t::none})
        {
            failure = injected;
            initializations = releases = mounts = unmounts = 0;
            logs.clear();
            s_tf_card = nullptr;
            s_tf_queue_available.store(false);
            s_mqtt_queued_messages_count.store(0);
            s_tf_queue_next_sequence = 0;
            reset_ram_queue();
            setup_mqtt_tf_queue();
            assert(s_mqtt_settings.qos == qos && initializations == 1);
            if (injected == failure_t::none)
            {
                assert(host_active && card_mounted && mounts == 1 && releases == 0 && unmounts == 0);
                assert(s_tf_card == &card && s_tf_queue_available.load());
                assert(s_mqtt_queued_messages_count.load() == 2 && s_tf_queue_next_sequence == 0x1003);
                assert(allocations == 0);
                // Leave the card unmounted for the next case.
                esp_vfs_fat_sdcard_unmount(TF_MOUNT_POINT, s_tf_card);
#if CONFIG_IDF_TARGET_ESP32P4
                sd_pwr_ctrl_del_on_chip_ldo(power_handle());
#else
                spi_bus_free(SPI2_HOST);
#endif
            }
            else
            {
                assert(!host_active && !card_mounted && s_tf_card == nullptr);
                assert(!s_tf_queue_available.load() && s_mqtt_queued_messages_count.load() == 0);
                assert(releases == (injected == failure_t::initialize ? 0U : 1U));
                assert(unmounts == (injected == failure_t::initialize || injected == failure_t::mount ? 0U : 1U));
                assert(logs_at(ESP_LOG_WARN) == (debugEnabled ? 1U : 0U));
                assert(allocations == (qos > 0 ? 1U : 0U) && s_mqtt_queue_fallback_status.load() == 0);
                allocation_ok = false;
                reset_ram_queue();
                s_mqtt_queue_fallback_status.store(0);
                setup_mqtt_tf_queue();
                assert(s_mqtt_ram_queue == nullptr && allocations == (qos > 0 ? 1U : 0U));
                assert(s_mqtt_queue_fallback_status.load() == 0);
                allocation_ok = true;
                assert(!host_active && !card_mounted);
            }
        }
        return;
    }
#endif
    logs.clear();
    s_tf_queue_available.store(false);
    reset_ram_queue();
    setup_mqtt_tf_queue();
    assert(logs_starting("TF card support is disabled") == (debugEnabled && qos > 0 ? 1U : 0U));
    assert(allocations == (qos > 0 ? 1U : 0U) && (s_mqtt_ram_queue != nullptr) == (qos > 0));
    assert(s_mqtt_queue_fallback_status.load() == 0);
}

int main()
{
    for (uint8_t qos = 0; qos <= 2; ++qos)
        for (const bool use_tf : {false, true})
            check_setup(qos, use_tf);
    std::puts("PASS: TF transport, QoS gating, FAT32/probe checks, cleanup, RAM fallback and backlog restoration");
}