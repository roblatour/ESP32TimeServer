// Exercises the real Ethernet transport watchdog in main/custom/net/ethernet_recovery.cpp. The recovery
// worker and PHY link status are scripted through their FreeRTOS and esp_eth_ioctl dependencies.
#include <cassert>
#include <cstdarg>
#include <cstring>
#include <string>
#include <vector>
#include "custom/net/ethernet_recovery.cpp"

static int s_handle_storage = 0;
static const TaskHandle_t s_supervisor = reinterpret_cast<TaskHandle_t>(uintptr_t{0x1000});
bool has_usable_network_address(EventBits_t bits) { return (bits & ETH_GOT_IP_BIT) != 0; }
static EventBits_t s_bits = 0;
static int64_t s_now_us = 100000000;
int64_t esp_timer_get_time() { return s_now_us; }
EventBits_t xEventGroupGetBits(EventGroupHandle_t) { return s_bits; }
static constexpr uint32_t PHY_UP = 4, PHY_DOWN = 0x7809, PHY_UNKNOWN = 0;
static uint32_t s_phy_status = PHY_UP;
esp_err_t esp_eth_ioctl(esp_eth_handle_t handle, esp_eth_io_cmd_t command, void *data)
{
    const auto *reg = static_cast<esp_eth_phy_reg_rw_data_t *>(data);
    assert(handle == &s_handle_storage && command == ETH_CMD_READ_PHY_REG && reg->reg_addr == 1);
    *reg->reg_value_p = s_phy_status;
    return ESP_OK;
}
static unsigned s_iterations = 0;
static bool s_jump = false, s_disconnect = false, s_restore = false, s_active_input = false;
static bool s_rx_active = false, s_recovered_then_dead = false;
static bool s_active_replies = false, s_sustained_shedding = false, s_disconnect_during_recovery = false;
static bool s_timing_drops = false, s_software_replies = false;
static unsigned s_watchdog_deferrals = 0, s_verification_deferrals = 0;
static int64_t s_restart_us = 0, s_recovery_duration_us = 0;
struct SimulationDone
{
};
struct Restart
{
    std::string reason;
};
void controlled_restart(const char *reason)
{
    s_restart_us = s_now_us;
    throw Restart{reason};
}
static std::vector<int64_t> s_attempts;
static ethernet_recovery_result_t s_result = ethernet_recovery_result_t::no_ip;
static bool s_notify_pending = false;
static uint32_t s_notification = 0;
TaskHandle_t xTaskGetCurrentTaskHandle() { return s_supervisor; }
BaseType_t xTaskNotifyWait(uint32_t, uint32_t, uint32_t *result, TickType_t)
{
    if (!s_notify_pending)
        return pdFALSE;
    *result = s_notification;
    s_notify_pending = false;
    return pdTRUE;
}
// The recovery worker completes with the scripted result after the scripted duration.
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t task, const char *, uint32_t, void *parameter, UBaseType_t,
                                   TaskHandle_t *, BaseType_t)
{
    assert(task == ethernet_recovery_worker_task && parameter == s_supervisor);
    s_attempts.push_back(s_now_us);
    s_now_us += s_recovery_duration_us;
    if (s_disconnect_during_recovery)
    {
        s_phy_status = PHY_DOWN;
        s_ethernet_connected = false;
        s_last_physical_link_down_us = s_now_us;
    }
    if (s_result == ethernet_recovery_result_t::recovered)
        s_hw_tx_timestamp_recovery_requested = false;
    const auto result = s_recovered_then_dead && s_attempts.size() > 1
                            ? ethernet_recovery_result_t::receive_unavailable
                            : s_result;
    s_notification = static_cast<uint32_t>(result) + 1;
    s_notify_pending = true;
    return pdPASS;
}
void esp_log_write(esp_log_level_t level, const char *, const char *format, ...)
{
    if (level != ESP_LOG_WARN)
        return;
    if (std::strcmp(format, "Ethernet watchdog recovery deferred: timing-state drops") == 0)
        ++s_watchdog_deferrals;
    if (std::strcmp(format, "Ethernet recovery verification deferred: timing-state drops") == 0)
        ++s_verification_deferrals;
}

void vTaskDelay(TickType_t ticks)
{
    if (++s_iterations > 1400)
        throw SimulationDone{};
    s_now_us += s_jump ? 200000000 : static_cast<int64_t>(pdTICKS_TO_MS(ticks)) * 1000;
    s_jump = false;
    if (s_disconnect)
    {
        s_last_physical_link_down_us = s_now_us;
        s_ethernet_connected = false;
        s_phy_status = PHY_DOWN;
        s_disconnect = false;
    }
    if (s_restore)
    {
        s_last_ntp_input_us = s_now_us;
        s_ntp_input_count.fetch_add(1);
        s_ethernet_rx_frames.fetch_add(1);
        s_last_hardware_ntp_response_us = s_now_us;
        s_bits = ETH_GOT_IP_BIT;
        s_mqtt_connected = true;
        s_restore = false;
    }
    if (s_active_input)
    {
        s_last_ntp_input_us = s_now_us;
        s_ntp_input_count.fetch_add(1);
    }
    if (s_rx_active)
        s_ethernet_rx_frames.fetch_add(1);
    if (s_active_replies)
    {
        s_last_ntp_response_us = s_now_us;
        s_last_hardware_ntp_response_us = s_now_us;
    }
    if (s_sustained_shedding)
        s_last_load_shedding_us = s_now_us;
    if (s_timing_drops)
        s_last_ntp_timing_drop_us = s_now_us;
    if (s_software_replies)
        s_last_ntp_software_reply_us = s_last_ntp_response_us = s_now_us;
}

static void reset()
{
    s_eth_handle = &s_handle_storage;
    s_now_us = 100000000;
    s_iterations = 0;
    s_attempts.clear();
    s_notify_pending = false;
    s_bits = 0;
    s_ntp_input_count = 1;
    s_ethernet_rx_frames = 0;
    s_last_ntp_input_us = 60000000;
    s_first_ntp_input_us = 60000000;
    s_last_ntp_response_us = 60000000;
    s_last_load_shedding_us = 60000000;
    s_last_hardware_ntp_response_us = 60000000;
    s_last_physical_link_down_us = 0;
    s_ethernet_connected = true;
    s_ipv4_ever_acquired = true;
    s_mqtt_has_connected = true;
    s_ntp_external_responses_enabled = true;
    s_phy_status = PHY_UP;
    s_mqtt_connected = false;
    s_hw_tx_timestamp_recovery_requested = false;
    s_last_ntp_timing_drop_us = s_last_ntp_software_reply_us = 0;
    s_timing_drops = s_software_replies = false;
    s_watchdog_deferrals = s_verification_deferrals = 0;
    s_ntp_transport_health = ntp_transport_health_t::idle;
    s_result = ethernet_recovery_result_t::no_ip;
    s_jump = s_disconnect = s_restore = s_active_input = false;
    s_rx_active = s_recovered_then_dead = false;
    s_active_replies = s_sustained_shedding = s_disconnect_during_recovery = false;
    s_restart_us = s_recovery_duration_us = 0;
}
static bool run()
{
    try
    {
        ethernet_transport_recovery_task(nullptr);
    }
    catch (const Restart &restart)
    {
        assert(restart.reason == "ethernet_recovery_failed" ||
               restart.reason == "ethernet_recovery_timestamp_unverified");
        return true;
    }
    catch (const SimulationDone &)
    {
        return false;
    }
    assert(false);
    return false;
}
int main()
{
    // PTP services are compiled in and disabled at runtime here; their health inputs stay idle.
    mqttEnabled = ntpServerEnabled = true;
    ptpL2ServerEnabled = ptpL3ServerEnabled = false;
    s_ptp_clock_ready = true;
    ntpHoldoverDurationUs = 120000000;
    for (const auto result : {ethernet_recovery_result_t::no_ip,
                              ethernet_recovery_result_t::receive_unavailable,
                              ethernet_recovery_result_t::retry_later,
                              ethernet_recovery_result_t::driver_failed,
                              ethernet_recovery_result_t::timestamp_failed})
    {
        reset();
        s_result = result;
        s_jump = true;
        s_recovery_duration_us = 20000000;
        assert(run());
        assert(s_attempts.size() == 1 && s_attempts[0] == 300000000);
        assert(s_restart_us == s_attempts[0] + s_recovery_duration_us);
    }
    reset();
    s_disconnect = true;
    assert(!run() && s_attempts.empty());
    reset();
    s_restore = true;
    assert(!run() && s_attempts.empty());
    reset();
    s_result = ethernet_recovery_result_t::recovered;
    s_bits = ETH_GOT_IP_BIT;
    s_last_ntp_input_us = s_now_us;
    s_hw_tx_timestamp_recovery_requested = true;
    s_active_input = true;
    assert(run() && s_attempts.size() == 1);
    reset();
    s_result = ethernet_recovery_result_t::timestamp_failed;
    assert(run() && s_attempts.size() == 1 && s_attempts[0] == 135000000);
    reset();
    s_ethernet_connected = false;
    s_phy_status = PHY_DOWN;
    assert(!run() && s_attempts.empty());
    reset();
    s_bits = ETH_GOT_IP_BIT;
    s_mqtt_connected = true;
    s_last_load_shedding_us = 0;
    assert(!run() && s_attempts.empty());
    reset();
    s_bits = ETH_GOT_IP_BIT;
    s_last_load_shedding_us = 0;
    s_rx_active = true;
    assert(!run() && s_attempts.empty());
    reset();
    s_bits = ETH_GOT_IP_BIT;
    s_mqtt_has_connected = false;
    s_last_hardware_ntp_response_us = s_last_ntp_input_us.load() + 1000;
    assert(run() && s_attempts.size() == 1);
    reset();
    s_ntp_input_count = 0;
    s_first_ntp_input_us = s_last_ntp_input_us = s_last_load_shedding_us = 0;
    assert(run() && s_attempts.size() == 1);
    reset();
    s_ethernet_connected = false;
    assert(run() && s_attempts.size() == 1);
    reset();
    s_phy_status = PHY_UNKNOWN;
    assert(run() && s_attempts.size() == 1);
    reset();
    s_bits = ETH_GOT_IP_BIT;
    s_result = ethernet_recovery_result_t::recovered;
    s_recovered_then_dead = true;
    assert(run() && s_attempts.size() == 2);
    reset();
    s_disconnect_during_recovery = true;
    assert(!run() && s_attempts.size() == 1 && s_restart_us == 0);
    reset();
    s_result = ethernet_recovery_result_t::link_unavailable;
    s_disconnect_during_recovery = true;
    assert(!run() && s_attempts.size() == 1 && s_restart_us == 0);
    reset();
    s_bits = ETH_GOT_IP_BIT;
    s_last_ntp_input_us = s_last_ntp_response_us = s_now_us;
    s_active_input = s_rx_active = s_active_replies = s_sustained_shedding = true;
    assert(!run() && s_attempts.empty());
    reset();
    s_bits = ETH_GOT_IP_BIT;
    s_active_input = s_timing_drops = true;
    assert(!run() && s_attempts.empty() && s_watchdog_deferrals == 3);
    assert(s_ntp_transport_health == ntp_transport_health_t::healthy);
    reset();
    s_bits = ETH_GOT_IP_BIT;
    s_last_ntp_timing_drop_us = s_now_us; // an old timing drop must not mask a genuine silent transport
    assert(run() && s_attempts.size() == 1 && s_attempts[0] == 135000000);
    for (bool timing_drops : {false, true})
    {
        reset();
        s_bits = ETH_GOT_IP_BIT;
        s_result = ethernet_recovery_result_t::recovered;
        s_hw_tx_timestamp_recovery_requested = true;
        s_active_input = true;
        s_timing_drops = timing_drops;
        s_software_replies = !timing_drops;
        assert(!run() && s_attempts.size() == 1 && s_verification_deferrals == (timing_drops ? 1U : 0U));
    }
    std::puts("PASS: first failed attempt restarts immediately, no-MQTT/no-input detection, stale link, healthy shedding, cable loss");
    std::puts("PASS: recent timing drops and software replies defer recovery verification; expired drops do not hide network failure");
}
