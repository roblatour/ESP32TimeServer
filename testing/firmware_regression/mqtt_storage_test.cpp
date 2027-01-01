// Exercises the real MQTT queue storage (main/custom/mqtt/mqtt_storage.cpp), the destination binding in
// mqtt_service.cpp and the queue status indicators in ui/status_display.cpp. File and directory access is faked.
// Argument: the MQTT QoS under test.
#include <array>
#include <atomic>
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <string>
#include <vector>
#include <dirent.h>
#include <unistd.h>
#include "esp_heap_caps.h"
#include "esp_log.h"

static unsigned logs = 0;
void esp_log_write(esp_log_level_t, const char *, const char *, ...) { ++logs; }

static size_t free_heap = 256 * 1024, largest_block = 128 * 1024;
static bool fail_allocation = false, fragment_after_allocation = false;
static unsigned allocations = 0, frees = 0;
static size_t allocated_bytes = 0;
size_t heap_caps_get_free_size(uint32_t caps)
{
    assert(caps == (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    return free_heap - allocated_bytes;
}
size_t heap_caps_get_largest_free_block(uint32_t caps)
{
    assert(caps == (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    return allocated_bytes && fragment_after_allocation ? 16 * 1024 - 1 : largest_block;
}
void *heap_caps_malloc(size_t bytes, uint32_t caps)
{
    assert(caps == (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    ++allocations;
    if (fail_allocation)
        return nullptr;
    allocated_bytes += bytes;
    void *result = std::malloc(bytes);
    assert(result != nullptr);
    return result;
}
void heap_caps_free(void *storage)
{
    ++frees;
    allocated_bytes = 0;
    std::free(storage);
}

enum class failure_t
{
    none,
    directory_open,
    directory_read,
    directory_close,
    open,
    write,
    flush,
    sync,
    close,
    rename,
    remove,
    seek,
    tell,
    read,
    disk_full_once,
    disk_full
};
static failure_t failure = failure_t::none;
static std::vector<std::string> names;
static size_t directory_index = 0;
static unsigned writes = 0, removes = 0, publishes = 0;
static bool publish_ok = true;
static std::string stored_payload = "stored";
static std::string published;
struct host_dir
{
};
static DIR mock_directory;
DIR *opendir(const char *path)
{
    assert(std::strcmp(path, "/tfcard/Queue") == 0);
    directory_index = 0;
    if (failure == failure_t::directory_open)
    {
        errno = EIO;
        return nullptr;
    }
    return &mock_directory;
}
dirent *readdir(DIR *)
{
    static dirent entry;
    if (failure == failure_t::directory_read)
    {
        errno = EIO;
        return nullptr;
    }
    if (directory_index >= names.size())
        return nullptr;
    std::snprintf(entry.d_name, sizeof(entry.d_name), "%s", names[directory_index++].c_str());
    return &entry;
}
int closedir(DIR *) { return failure == failure_t::directory_close ? -1 : 0; }
int fsync(int)
{
    if (failure == failure_t::sync)
    {
        errno = EIO;
        return -1;
    }
    return 0;
}
static FILE *test_fopen(const char *, const char *mode)
{
    if (failure == failure_t::open)
    {
        errno = EIO;
        return nullptr;
    }
    FILE *file = std::tmpfile();
    assert(file != nullptr);
    if (std::strcmp(mode, "rb") == 0)
    {
        assert(std::fwrite(stored_payload.data(), 1, stored_payload.size(), file) == stored_payload.size());
        std::rewind(file);
    }
    return file;
}
static size_t test_fwrite(const void *data, size_t size, size_t count, FILE *file)
{
    ++writes;
    if (failure == failure_t::disk_full ||
        (failure == failure_t::disk_full_once && writes == 1))
    {
        errno = ENOSPC;
        return 0;
    }
    if (failure == failure_t::write)
    {
        errno = EIO;
        return 0;
    }
    return std::fwrite(data, size, count, file);
}
static int test_fflush(FILE *file)
{
    if (failure == failure_t::flush)
    {
        errno = EIO;
        return -1;
    }
    return std::fflush(file);
}
static int test_fileno(FILE *) { return 1; }
static int test_fclose(FILE *file)
{
    const int result = std::fclose(file);
    if (failure == failure_t::close)
    {
        errno = EIO;
        return -1;
    }
    return result;
}
static int test_rename(const char *, const char *)
{
    if (failure == failure_t::rename)
    {
        errno = EIO;
        return -1;
    }
    names.push_back("R0000002.003");
    return 0;
}
static int test_unlink(const char *path)
{
    if (std::strstr(path, ".TMP"))
        return 0;
    ++removes;
    if (failure == failure_t::remove)
    {
        errno = EIO;
        return -1;
    }
    if (!names.empty())
        names.erase(names.begin());
    return 0;
}
static int test_fseek(FILE *file, long offset, int origin)
{
    if (failure == failure_t::seek)
    {
        errno = EIO;
        return -1;
    }
    return std::fseek(file, offset, origin);
}
static long test_ftell(FILE *file) { return failure == failure_t::tell ? -1 : std::ftell(file); }
static size_t test_fread(void *data, size_t size, size_t count, FILE *file)
{
    return failure == failure_t::read ? 0 : std::fread(data, size, count, file);
}
#define fopen test_fopen
#define fileno test_fileno
#define unlink test_unlink
#define fwrite test_fwrite
#define fflush test_fflush
#define fclose test_fclose
#define rename test_rename
#define fseek test_fseek
#define ftell test_ftell
#define fread test_fread
#include "custom/mqtt/mqtt_storage.cpp"
#define TAG mqtt_service_TAG
#include "custom/mqtt/mqtt_service.cpp"
#undef TAG
#undef fopen
#undef fwrite
#undef fflush
#undef fclose
#undef rename
#undef fseek
#undef ftell
#undef fread
#undef fileno
#undef unlink
#include "custom/ui/status_display.cpp"

// Publishing succeeds (or, for QoS 2, completes) according to publish_ok.
int esp_mqtt_client_publish(esp_mqtt_client_handle_t, const char *, const char *data, int len, int, int)
{
    ++publishes;
    published.assign(data, static_cast<size_t>(len));
    if (!publish_ok)
        return -1;
    s_mqtt_restart_publish_completed.store(true);
    return 1;
}
bool webui::mqtt_settings_snapshot(webui::MqttSettings &out)
{
    out = {};
    out.generation = s_mqtt_settings.generation;
    out.features = webui::feature_mqtt;
    return true;
}

static sync_state_t sync_state;
sync_state_t get_sync_state_snapshot() { return sync_state; }
static bool holdover = false;
bool time_service_holdover_active() { return holdover; }
static int64_t now_us = 0;
int64_t esp_timer_get_time() { return now_us; }
static unsigned rgb_red = 0, rgb_green = 0, rgb_blue = 0;
esp_err_t led_strip_set_pixel(led_strip_handle_t, uint32_t, uint32_t red, uint32_t green, uint32_t blue)
{
    rgb_red = red;
    rgb_green = green;
    rgb_blue = blue;
    return ESP_OK;
}
static unsigned pwm[3]{}, pwm_updates = 0;
esp_err_t ledc_set_duty(ledc_mode_t, ledc_channel_t channel, uint32_t duty)
{
    pwm[channel] = duty;
    return ESP_OK;
}
esp_err_t ledc_update_duty(ledc_mode_t, ledc_channel_t)
{
    ++pwm_updates;
    return ESP_OK;
}
// Not reached here; defined because the generated defaults cannot name these vendor types.
esp_err_t led_strip_refresh(led_strip_handle_t) { return ESP_OK; }
esp_err_t led_strip_new_rmt_device(const led_strip_config_t *, const led_strip_rmt_config_t *, led_strip_handle_t *) { return ESP_FAIL; }
esp_err_t ledc_timer_config(const ledc_timer_config_t *) { return ESP_FAIL; }
esp_err_t ledc_channel_config(const ledc_channel_config_t *) { return ESP_FAIL; }
esp_err_t esp_vfs_fat_sdmmc_mount(const char *, const sdmmc_host_t *, const void *, const esp_vfs_fat_mount_config_t *, sdmmc_card_t **) { return ESP_FAIL; }
esp_err_t esp_vfs_fat_sdcard_unmount(const char *, sdmmc_card_t *) { return ESP_FAIL; }
FRESULT f_getfree(const char *, DWORD *, FATFS **) { return FR_OK; }
esp_err_t sd_pwr_ctrl_new_on_chip_ldo(const sd_pwr_ctrl_ldo_config_t *, sd_pwr_ctrl_handle_t *) { return ESP_FAIL; }
esp_err_t sd_pwr_ctrl_del_on_chip_ldo(sd_pwr_ctrl_handle_t) { return ESP_FAIL; }

static void check_status()
{
    s_ethernet_connected.store(true);
    s_gnss_locked.store(true);
    s_startup_network_gate_met.store(true);
    s_open_for_business_message_written.store(true);
    webuiRgbLedBrightnessPercent.store(100, std::memory_order_release);
    rgbLedModule = 2;
    control_RGB_LED(RGB_LED_Colour::red, true);
    assert(pwm[0] == 255 && pwm[1] == 0 && pwm[2] == 0 && pwm_updates == 3);
    rgbLedModule = 3;
    control_RGB_LED(RGB_LED_Colour::red, true);
    assert(pwm[0] == 0 && pwm[1] == 255 && pwm[2] == 255 && pwm_updates == 6);
    control_RGB_LED(RGB_LED_Colour::off, true);
    assert(pwm[0] == 255 && pwm[1] == 255 && pwm[2] == 255 && pwm_updates == 9);
    rgbLedModule = 0;
    rgb_red = rgb_green = rgb_blue = 17;
    control_RGB_LED(RGB_LED_Colour::blue, true);
    assert(pwm_updates == 9 && rgb_red == 17 && rgb_green == 17 && rgb_blue == 17);
    rgbLedModule = 1;
    s_mqtt_connected.store(false);
    for (const int code : {16, 17})
    {
        s_mqtt_queue_fallback_status.store(code);
        assert(get_required_top_line_message() == code);
        assert(std::strcmp(lcd_alert_indicator(code), code == 16 ? "[Q]" : "[q]") == 0);
        now_us = 0;
        update_RGB_LED();
        assert(rgb_red == 0 && rgb_green == 128 && rgb_blue == 128);
        now_us = 1000000;
        update_RGB_LED();
        assert(rgb_red == 0 && rgb_green == (code == 16 ? 128U : 0U) &&
               rgb_blue == (code == 16 ? 128U : 0U));
        s_ethernet_connected.store(false);
        assert(get_required_top_line_message() == 1);
        s_ethernet_connected.store(true);
        sync_state.faults.pps_missing = true;
        assert(get_required_top_line_message() == 5);
        sync_state.faults.pps_missing = false;
        holdover = true;
        assert(get_required_top_line_message() == 15);
        holdover = false;
    }
    s_mqtt_queue_fallback_status.store(0);
    s_mqtt_connected.store(true);

    // Startup: solid blue without PPS or network, cyan flashing once PPS waits on the network, then blue rules.
    s_open_for_business_message_written.store(false);
    const auto startup_led = [](bool network, bool pps, bool qualifying, int64_t second)
    {
        s_startup_network_gate_met.store(network);
        s_pps_discipline_active.store(pps);
        s_gnss_pps_startup_qualification_in_progress.store(qualifying);
        now_us = second * 1000000;
        update_RGB_LED();
        return std::array<unsigned, 3>{rgb_red, rgb_green, rgb_blue};
    };
    using rgb_t = std::array<unsigned, 3>;
    assert((startup_led(false, false, false, 1) == rgb_t{0, 0, 255}));
    assert((startup_led(false, false, true, 1) == rgb_t{0, 0, 255}));
    assert((startup_led(false, true, false, 0) == rgb_t{0, 255, 255}));
    assert((startup_led(false, true, false, 1) == rgb_t{0, 0, 0}));
    assert((startup_led(true, false, false, 1) == rgb_t{0, 0, 255}));
    assert((startup_led(true, true, false, 1) == rgb_t{0, 0, 0}));
    assert((startup_led(true, false, true, 0) == rgb_t{0, 0, 255}));
    s_startup_network_gate_met.store(true);
    s_pps_discipline_active.store(false);
    s_gnss_pps_startup_qualification_in_progress.store(false);
    s_open_for_business_message_written.store(true);
}

static void reset()
{
    if (s_mqtt_ram_queue != nullptr)
    {
        s_mqtt_ram_queue->~mqtt_ram_queue_t();
        heap_caps_free(s_mqtt_ram_queue);
    }
    s_mqtt_ram_queue = nullptr;
    s_mqtt_ram_queue_allocation_attempted = false;
    s_mqtt_queue_fallback_status.store(0);
    s_tf_queue_available.store(true);
    s_mqtt_connected.store(true);
    s_mqtt_queued_messages_count.store(2);
    s_mqtt_queued_messages_discarded = 0;
    s_tf_queue_next_sequence = 0x2003;
    names = {"R0000001.002", "R0000000.001"};
    failure = failure_t::none;
    fail_allocation = fragment_after_allocation = false;
    free_heap = 256 * 1024;
    largest_block = 128 * 1024;
    allocations = frees = writes = removes = publishes = logs = 0;
    publish_ok = true;
    stored_payload = "stored";
    published.clear();
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    const int qos = std::atoi(argv[1]);
    assert(qos >= 0 && qos <= 2);
    s_mqtt_client = reinterpret_cast<esp_mqtt_client_handle_t>(&mock_directory);
    mqttEnabled = true;
#if !CONFIG_HEAP_ABORT_WHEN_ALLOCATION_FAILS
    reset();
    s_mqtt_settings.qos = 1;
    s_tf_queue_available = false;
    assert(mqtt_allocate_ram_queue() && mqtt_enqueue_report("previous destination"));
    mqtt_prepare_destination_queue(true);
    assert(s_mqtt_ram_queue->count() == 0 && s_mqtt_queued_messages_count == 0 && publishes == 0);

    reset();
    names = {"R0000000.001"};
    mqtt_prepare_destination_queue(true);
    assert(names.empty() && removes == 1 && writes == 1 && s_tf_queue_available);
    assert(s_mqtt_queued_messages_count == 0 && publishes == 0);

    reset();
    stored_payload = "\n1883\n\n";
    mqtt_prepare_destination_queue(false);
    assert(removes == 0 && writes == 0 && s_tf_queue_available && s_mqtt_queued_messages_count == 2);

    reset();
    failure = failure_t::remove;
    mqtt_prepare_destination_queue(true);
    assert(!s_tf_queue_available && writes == 0 && publishes == 0 && s_mqtt_queued_messages_count == 0);

    reset();
    mqtt_prepare_destination_queue(true);
    assert(!s_tf_queue_available && writes == 0 && publishes == 0);
    reset();
    names = {"README.txt", "R+000000.001", "R0000000.01x", "R0000000.001.TMP"};
    mqtt_prepare_destination_queue(true);
    assert(removes == 0 && names.size() == 4 && publishes == 0);
    reset();
    names.assign(300, "unrelated.txt");
    mqtt_prepare_destination_queue(true);
    assert(!s_tf_queue_available && directory_index == 257 && removes == 0 && writes == 0);
#endif
    s_mqtt_settings.qos = static_cast<uint8_t>(qos);
    reset();
    check_status();
    std::puts("PASS: Startup LED: solid blue without PPS or network, cyan flashing while disciplined PPS waits on the network");
    mqtt_tf_queue_snapshot_t snapshot;
    assert(mqtt_tf_queue_files(snapshot));
    assert(snapshot.count == 2 && snapshot.next_sequence == 0x1003);
    assert(std::strcmp(snapshot.oldest_path, "/tfcard/Queue/R0000000.001") == 0);
    assert(allocations == 0);
    if (qos == 0)
    {
        assert(!mqtt_allocate_ram_queue() && !mqtt_enqueue_report("new"));
        mqtt_send_queued_messages();
        assert(allocations == 0 && writes == 0 && publishes == 0);
#if !CONFIG_HEAP_ABORT_WHEN_ALLOCATION_FAILS
        s_tf_queue_available = false;
        s_mqtt_settings.qos = 1;
        assert(mqtt_allocate_ram_queue() && allocations == 1);
        assert(mqtt_enqueue_report("live") && s_mqtt_queued_messages_count == 1);
        s_mqtt_settings.qos = 0;
        mqtt_send_queued_messages();
        assert(publishes == 0 && s_mqtt_queued_messages_count == 1);
        s_mqtt_settings.qos = 2;
        assert(mqtt_allocate_ram_queue() && allocations == 1);
        s_mqtt_connected = true;
        mqtt_send_queued_messages();
        assert(publishes == 1 && s_mqtt_queued_messages_count == 0);
#endif
        std::puts("PASS: live QoS 0/1/2 queue allocation, paused backlog and reuse");
        return 0;
    }
#if CONFIG_HEAP_ABORT_WHEN_ALLOCATION_FAILS
    assert(!mqtt_allocate_ram_queue() && allocations == 0);
    failure = failure_t::open;
    assert(!mqtt_enqueue_report("lost"));
    assert(s_mqtt_queue_fallback_status.load() == 17 && allocations == 0);
    std::puts("PASS: Q/q LCD and teal LED status; abort-on-OOM builds never risk optional queue allocation");
    return 0;
#else

    assert(mqtt_enqueue_report("new") && allocations == 0);
    assert(s_tf_queue_available.load() && s_mqtt_queued_messages_count.load() == 3);
    for (const failure_t injected : {failure_t::open, failure_t::write, failure_t::flush,
                                     failure_t::sync, failure_t::close, failure_t::rename,
                                     failure_t::directory_open, failure_t::directory_read,
                                     failure_t::directory_close})
    {
        reset();
        failure = injected;
        assert(mqtt_enqueue_report("new"));
        assert(!s_tf_queue_available.load() && s_mqtt_queue_fallback_status.load() == 16);
        assert(allocations == 1 && removes == 0);
        assert(s_mqtt_queued_messages_count.load() == 1 && s_mqtt_queued_messages_discarded == 0);
        const char *front = nullptr;
        size_t length = 0;
        assert(s_mqtt_ram_queue->front(front, length) && std::string(front, length) == "new");
        mqtt_send_queued_messages();
        assert(published == "new" && s_mqtt_queued_messages_count.load() == 0);
        assert(s_mqtt_queue_fallback_status.load() == 16);
        assert((logs > 0) == bool(debugEnabled));
    }
    for (const failure_t injected : {failure_t::directory_open, failure_t::directory_read,
                                     failure_t::directory_close, failure_t::open, failure_t::seek,
                                     failure_t::tell, failure_t::read, failure_t::close, failure_t::remove})
    {
        reset();
        failure = injected;
        mqtt_send_queued_messages();
        assert(!s_tf_queue_available.load() && s_mqtt_queue_fallback_status.load() == 16);
        const unsigned expected_allocations =
            injected == failure_t::read || injected == failure_t::close || injected == failure_t::remove ? 2 : 1;
        assert(allocations == expected_allocations && s_mqtt_queued_messages_count.load() == 0);
        assert(mqtt_enqueue_report("after read failure"));
        assert(s_mqtt_queued_messages_count.load() == 1);
    }
    reset();
    publish_ok = false;
    mqtt_send_queued_messages();
    assert(s_tf_queue_available.load() && allocations == 1 && frees == 1 && removes == 0);
    reset();
    failure = failure_t::disk_full_once;
    assert(mqtt_enqueue_report("new") && s_tf_queue_available.load());
    assert(removes == 1 && s_mqtt_queued_messages_discarded == 1 && allocations == 0);
    reset();
    failure = failure_t::disk_full;
    names.assign(30, "R0000000.001");
    assert(mqtt_enqueue_report("new") && !s_tf_queue_available.load());
    assert(removes == 16 && writes == 17 && s_mqtt_queued_messages_discarded == 16);

    for (int condition = 0; condition < 4; ++condition)
    {
        reset();
        failure = failure_t::open;
        if (condition == 0)
            free_heap = sizeof(mqtt_ram_queue_t) + 64 * 1024 - 1;
        if (condition == 1)
            largest_block = sizeof(mqtt_ram_queue_t) - 1;
        if (condition == 2)
            fail_allocation = true;
        if (condition == 3)
            fragment_after_allocation = true;
        assert(!mqtt_enqueue_report("lost"));
        assert(s_mqtt_ram_queue == nullptr && s_mqtt_queue_fallback_status.load() == 17);
        assert(s_mqtt_queued_messages_count.load() == 0 && s_mqtt_queued_messages_discarded == 1);
        assert(allocations == (condition >= 2 ? 1U : 0U));
        assert(frees == (condition == 3 ? 1U : 0U));
        assert(!mqtt_enqueue_report("also lost"));
        assert(allocations == (condition >= 2 ? 1U : 0U));
        s_mqtt_queued_messages_count.store(1);
        mqtt_send_queued_messages();
        assert(publishes == 0);
    }
    reset();
    free_heap = sizeof(mqtt_ram_queue_t) + 64 * 1024;
    assert(mqtt_allocate_ram_queue());
    assert(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) == 64 * 1024);
    assert(mqtt_allocate_ram_queue() && allocations == 1);
    reset();
    stored_payload.assign(2048, 'L');
    mqtt_send_queued_messages();
    assert(published == stored_payload && allocations == 1 && frees == 1);
    reset();
    stored_payload.assign(2048, 'L');
    fail_allocation = true;
    mqtt_send_queued_messages();
    assert(s_tf_queue_available.load() && publishes == 0 && removes == 0);
    reset();
    stored_payload.assign(MQTT_TF_REPORT_READ_LIMIT + 1, 'X');
    mqtt_send_queued_messages();
    assert(s_tf_queue_available.load() && allocations == 0 && removes == 1);
    assert(s_mqtt_queued_messages_discarded == 1);
    reset();
    std::puts("PASS: Q/q LCD and teal LED status; dynamic RAM queue, safe heap thresholds, TF write/read/scan failures, bounded FIFO eviction and one-shot fallback");
#endif
}
