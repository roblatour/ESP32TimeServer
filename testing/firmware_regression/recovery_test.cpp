// Exercises the real Ethernet transport restart, PHY link check and recovery supervision in
// main/custom/net/ethernet_recovery.cpp.
#include <cassert>
#include <string>
#include "custom/net/ethernet_recovery.cpp"

static int s_handle_storage = 0;
static const esp_eth_handle_t s_driver_handle = &s_handle_storage;
static const TaskHandle_t s_supervisor = reinterpret_cast<TaskHandle_t>(uintptr_t{0x1000});
static const SemaphoreHandle_t s_mutex = reinterpret_cast<SemaphoreHandle_t>(uintptr_t{0x2000});

bool L2_ONLY = false;
bool IPV4_ENABLED = true;
bool IPV6_ENABLED = true;
static uint8_t s_ip_mode = 0;
namespace webui
{
uint8_t effective_ip_mode() { return s_ip_mode; }
}

static unsigned s_ptp_invalidations = 0;
void ptp_invalidate_service() { ++s_ptp_invalidations; }
static int64_t s_now_us = 100000000;
static EventBits_t s_bits = ETH_CONNECTED_BIT | ETH_GOT_IP_BIT;
static bool s_started = true, s_deliver_rx = true, s_old_rx_only = false, s_lock_available = true;
static bool s_create_worker = true, s_worker_hung = false, s_notify_pending = false;
static uint32_t s_notification = 0, s_requested_wait_ms = 0;
static esp_err_t s_stop_result = ESP_OK, s_start_result = ESP_OK, s_ptp_result = ESP_OK, s_phy_result = ESP_OK;
static uint32_t s_phy_status = 4, s_phy_reads = 0;
static unsigned int s_active_mac_reports = 0;
static esp_err_t s_active_mac_report_result = ESP_OK;
static EventBits_t s_start_bits = ETH_CONNECTED_BIT | ETH_GOT_IP_BIT;
esp_err_t log_active_ethernet_mac()
{
    ++s_active_mac_reports;
    return s_active_mac_report_result;
}
esp_err_t esp_eth_ioctl(esp_eth_handle_t handle, esp_eth_io_cmd_t command, void *data)
{
    const auto *reg = static_cast<esp_eth_phy_reg_rw_data_t *>(data);
    assert(handle == s_driver_handle && command == ETH_CMD_READ_PHY_REG && reg->reg_addr == 1);
    ++s_phy_reads;
    *reg->reg_value_p = s_phy_status;
    return s_phy_result;
}
int64_t esp_timer_get_time() { return s_now_us; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t semaphore, TickType_t)
{
    assert(semaphore == s_mutex);
    return s_lock_available ? pdTRUE : pdFALSE;
}
BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
EventBits_t xEventGroupClearBits(EventGroupHandle_t, EventBits_t bits)
{
    const EventBits_t previous = s_bits;
    s_bits &= ~bits;
    return previous;
}
EventBits_t xEventGroupGetBits(EventGroupHandle_t) { return s_bits; }
void vTaskDelay(TickType_t ticks)
{
    s_now_us += static_cast<int64_t>(pdTICKS_TO_MS(ticks)) * 1000;
    if (s_started && s_deliver_rx)
        s_ethernet_rx_frames.fetch_add(1);
}
EventBits_t xEventGroupWaitBits(EventGroupHandle_t, EventBits_t bits, BaseType_t, BaseType_t, TickType_t ticks)
{
    if ((s_bits & bits) == 0)
        vTaskDelay(ticks);
    return s_bits;
}
esp_err_t esp_eth_stop(esp_eth_handle_t handle)
{
    assert(handle == s_driver_handle);
    s_started = false;
    s_ethernet_connected = false;
    if (s_old_rx_only)
        s_ethernet_rx_frames.fetch_add(1);
    return s_stop_result;
}
esp_err_t esp_eth_start(esp_eth_handle_t handle)
{
    assert(handle == s_driver_handle);
    s_started = true;
    s_bits = s_start_bits;
    s_ethernet_connected = (s_bits & ETH_CONNECTED_BIT) != 0;
    return s_start_result;
}
static unsigned s_l2_filters = 0, s_l3_filters = 0, s_filter_removals = 0;
static esp_err_t add_filter(esp_eth_mac_t *, uint8_t *address)
{
    ++(address == PTP_L2_MULTICAST_MAC ? s_l2_filters : s_l3_filters);
    return ESP_OK;
}
static esp_err_t remove_filter(esp_eth_mac_t *, uint8_t *)
{
    ++s_filter_removals;
    return ESP_OK;
}
static esp_eth_mac_t s_mac{add_filter, remove_filter, nullptr};
esp_err_t esp_eth_get_mac_instance(esp_eth_handle_t, esp_eth_mac_t **mac)
{
    *mac = &s_mac;
    return ESP_OK;
}
esp_err_t esp_eth_mac_ptp_enable(esp_eth_mac_t *, const eth_mac_ptp_config_t *) { return s_ptp_result; }
esp_err_t esp_eth_mac_get_ptp_time(esp_eth_mac_t *, eth_mac_time_t *time)
{
    time->seconds = static_cast<uint32_t>(s_now_us / 1000000);
    time->nanoseconds = static_cast<uint32_t>(s_now_us % 1000000) * 1000;
    return ESP_OK;
}
void record_hw_tx_timestamp_result(bool valid) { assert(valid); }
struct Restart
{
    std::string reason;
};
void controlled_restart(const char *reason) { throw Restart{reason}; }
struct TaskDeleted
{
};
void vTaskDelete(TaskHandle_t task)
{
    assert(task == nullptr);
    throw TaskDeleted{};
}
TaskHandle_t xTaskGetCurrentTaskHandle() { return s_supervisor; }
BaseType_t xTaskNotify(TaskHandle_t task, uint32_t value, eNotifyAction action)
{
    assert(task == s_supervisor && action == eSetValueWithOverwrite);
    s_notification = value;
    s_notify_pending = true;
    return pdTRUE;
}
BaseType_t xTaskNotifyWait(uint32_t, uint32_t, uint32_t *result, TickType_t ticks)
{
    if (ticks > 0)
        s_requested_wait_ms = pdTICKS_TO_MS(ticks);
    if (!s_notify_pending)
        return pdFALSE;
    *result = s_notification;
    s_notify_pending = false;
    return pdTRUE;
}
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t task, const char *, uint32_t stack, void *parameter,
                                   UBaseType_t priority, TaskHandle_t *, BaseType_t core)
{
    assert(stack == Ethernet_Transport_Recovery_Task_Stack_Size);
    assert(priority == 16 && core == 0 && parameter == s_supervisor);
    if (!s_create_worker)
        return pdFALSE;
    if (!s_worker_hung)
    {
        try
        {
            task(parameter);
        }
        catch (const TaskDeleted &)
        {
        }
    }
    return pdPASS;
}

static void reset()
{
    s_eth_handle = s_driver_handle;
    s_eth_netif = nullptr;
    s_hardware_ntp_transmit_mutex = s_time_mutex = s_mutex;
    s_now_us = 100000000;
    s_bits = s_start_bits = ETH_CONNECTED_BIT | ETH_GOT_IP_BIT;
    s_ethernet_rx_frames = 0;
    s_ethernet_connected = s_hardware_ntp_accepting = s_started = s_deliver_rx = true;
    s_ptp_clock_ready = s_ptp_comp_valid = s_ipv4_ever_acquired = true;
    s_ethernet_recovery_in_progress = false;
    s_old_rx_only = s_worker_hung = s_notify_pending = false;
    s_lock_available = s_create_worker = true;
    s_stop_result = s_start_result = s_ptp_result = s_phy_result = ESP_OK;
    s_phy_status = 4;
    s_phy_reads = 0;
    s_active_mac_reports = 0;
    s_active_mac_report_result = ESP_OK;
    s_ip_mode = 0;
    IPV6_ENABLED = true;
    ntpServerEnabled = true;
    ptpL2ServerEnabled = ptpL3ServerEnabled = false;
    s_ptp_l2_worker_ready = s_ptp_l3_udp_worker_ready = false;
    s_l2_filters = s_l3_filters = s_filter_removals = s_ptp_invalidations = 0;
    s_ptp_l2_tx_healthy = s_ptp_l2_rx_healthy = false;
}
int main()
{
    reset();
    assert(physical_ethernet_link_status() == physical_link_status_t::up && s_phy_reads == 2);
    s_ethernet_connected = false;
    assert(physical_ethernet_link_status() == physical_link_status_t::up);
    s_phy_status = 0x7809;
    assert(physical_ethernet_link_status() == physical_link_status_t::down);
    s_phy_result = ESP_FAIL;
    assert(physical_ethernet_link_status() == physical_link_status_t::unknown);
    s_phy_result = ESP_OK;
    s_phy_status = 0xFFFF;
    assert(physical_ethernet_link_status() == physical_link_status_t::unknown);
    s_phy_status = 0;
    assert(physical_ethernet_link_status() == physical_link_status_t::unknown);
    reset();
    assert(restart_ethernet_transport() == ethernet_recovery_result_t::recovered);
    assert(s_active_mac_reports == 1);
    assert(!s_ethernet_recovery_in_progress && s_hardware_ntp_accepting);
    assert(s_ptp_invalidations == 1 && s_l2_filters == 0 && s_l3_filters == 0 && s_filter_removals == 0);
    // Prepared services need their filters restored even while disabled, for a later live enable.
    reset();
    s_ptp_l2_worker_ready = s_ptp_l3_udp_worker_ready = true;
    assert(restart_ethernet_transport() == ethernet_recovery_result_t::recovered);
    assert(s_l2_filters == 1 && s_l3_filters == 1 && s_filter_removals == 2);
    assert(s_ptp_l2_tx_healthy && s_ptp_l2_rx_healthy);
    reset();
    ptpL3ServerEnabled = true;
    s_ptp_l3_udp_worker_ready = true;
    IPV6_ENABLED = false;
    assert(restart_ethernet_transport() == ethernet_recovery_result_t::recovered);
    assert(s_l2_filters == 0 && s_l3_filters == 0 && s_filter_removals == 0);
    reset();
    s_active_mac_report_result = ESP_FAIL;
    assert(restart_ethernet_transport() == ethernet_recovery_result_t::driver_failed);
    assert(s_active_mac_reports == 1 && !s_ethernet_recovery_in_progress);
    reset();
    s_deliver_rx = false;
    s_old_rx_only = true;
    assert(restart_ethernet_transport() == ethernet_recovery_result_t::receive_unavailable);
    reset();
    s_start_bits = ETH_CONNECTED_BIT | ETH_GOT_IP6_BIT;
    assert(restart_ethernet_transport() == ethernet_recovery_result_t::no_ip);
    reset();
    s_ip_mode = 2;
    s_start_bits = ETH_CONNECTED_BIT | ETH_GOT_ROUTABLE_IP6_BIT;
    assert(restart_ethernet_transport() == ethernet_recovery_result_t::recovered);
    reset();
    s_start_bits = 0;
    assert(restart_ethernet_transport() == ethernet_recovery_result_t::driver_failed);
    reset();
    s_start_bits = 0;
    s_phy_status = 0x7809;
    assert(restart_ethernet_transport() == ethernet_recovery_result_t::link_unavailable);
    reset();
    s_stop_result = ESP_FAIL;
    assert(restart_ethernet_transport() == ethernet_recovery_result_t::driver_failed);
    reset();
    s_ptp_result = ESP_FAIL;
    assert(restart_ethernet_transport() == ethernet_recovery_result_t::timestamp_failed);
    reset();
    s_lock_available = false;
    assert(restart_ethernet_transport() == ethernet_recovery_result_t::retry_later);
    reset();
    assert(recover_ethernet_with_timeout() == ethernet_recovery_result_t::recovered);
    assert(s_requested_wait_ms == ETHERNET_RECOVERY_TIMEOUT_MS);
    reset();
    s_create_worker = false;
    assert(recover_ethernet_with_timeout() == ethernet_recovery_result_t::driver_failed);
    reset();
    s_worker_hung = true;
    try
    {
        (void)recover_ethernet_with_timeout();
        assert(false);
    }
    catch (const Restart &restart)
    {
        assert(restart.reason == "ethernet_recovery_timeout");
    }
    assert(s_requested_wait_ms == 45000);
    std::puts("PASS: real RX required after restart; IPv6 link-local rejected; independent PHY checks; 45-second recovery supervision");
}
