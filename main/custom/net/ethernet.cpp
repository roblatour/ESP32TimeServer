// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Ethernet driver, PHY, MAC address, event handlers and startup readiness.
#include "custom/net/ethernet.h"
#include "sdkconfig.h"
#include "custom/app/webui_bridge.h"
#include "custom/core/system.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/net/network_addresses.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/ptp/ptp_clock.h"
#include "custom/ptp/ptp_common.h"
#include "custom/ptp/ptp_l2_service.h"
#include "custom/ptp/ptp_l3_udp_service.h"
#include "custom/ui/lcd.h"
#include "custom/determine_stack_sizes.h"
#include "custom/webui/network_settings.h"
#include "esp_eth_netif_glue.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

esp_eth_handle_t s_eth_handle = nullptr;

esp_netif_t *s_eth_netif = nullptr;

EventGroupHandle_t s_net_event_group = nullptr;

// Duration of one byte on the current Ethernet link in ns (0 while the link speed is unknown). It moves hardware NTP
// receive time stamps from the start of the frame to its end (see ntp_hardware_receive_time).
std::atomic<uint32_t> s_eth_byte_time_ns{0};

std::atomic<bool> s_ethernet_connected{false};

std::atomic<bool> s_ipv4_ever_acquired{false};

std::atomic<int64_t> s_last_physical_link_down_us{0};

std::atomic<bool> s_ethernet_recovery_in_progress{false};

std::atomic<uint32_t> s_ethernet_rx_frames{0};

std::atomic<bool> s_startup_network_gate_met{false};

static bool configure_static_ip();

static void start_ethernet_driver();

// Records the duration of one byte at the negotiated link speed (0 = unknown, no receive time stamp correction)
static void update_ethernet_byte_time(bool connected)
{
    uint32_t byte_time_ns = 0;
    eth_speed_t speed = ETH_SPEED_MAX;
    if (connected && esp_eth_ioctl(s_eth_handle, ETH_CMD_G_SPEED, &speed) == ESP_OK)
        byte_time_ns = speed == ETH_SPEED_1000M ? 8 : speed == ETH_SPEED_100M ? 80
                                                  : speed == ETH_SPEED_10M    ? 800
                                                                              : 0;
    s_eth_byte_time_ns.store(byte_time_ns, std::memory_order_relaxed);
    if (connected && debugEnabled)
    {
        if (byte_time_ns != 0)
            ESP_LOGI(TAG, "Ethernet link speed %lu Mb/s", static_cast<unsigned long>(8000 / byte_time_ns));
        else
            ESP_LOGW(TAG, "Ethernet link speed unknown: NTP receive time stamps are not moved to the end of the frame");
    }
}

static void ethernet_event_handler(void *, esp_event_base_t, int32_t event, void *event_data)
{
    if (event_data == nullptr || *static_cast<esp_eth_handle_t *>(event_data) != s_eth_handle)
        return;

    switch (event)
    {
    case ETHERNET_EVENT_START:
        if (debugEnabled)
        {
            ESP_LOGI(TAG, "Ethernet driver started");
        }
        display_line(1, "Ethernet started");
        break;
    case ETHERNET_EVENT_CONNECTED:
        update_ethernet_byte_time(true);
        s_ethernet_connected.store(true);
        if (IPV6_ENABLED)
        {
            const esp_err_t result = esp_netif_create_ip6_linklocal(s_eth_netif);
            if (result != ESP_OK)
                ESP_LOGW(TAG, "Unable to create Ethernet IPv6 link-local address: %s", esp_err_to_name(result));
            refresh_network_ipv6_addresses();
        }
        if (mqttEnabled)
        {
            s_eth_link_connected_us.store(esp_timer_get_time());
            if (s_mqtt_has_connected.load(std::memory_order_acquire))
                s_mqtt_disconnected_since_us.store(esp_timer_get_time(), std::memory_order_release);
        }
        if (debugEnabled)
        {
            ESP_LOGI(TAG, "Ethernet link connected");
        }
        xEventGroupSetBits(s_net_event_group, ETH_CONNECTED_BIT);
        display_line(1, "Ethernet connected");
        break;
    case ETHERNET_EVENT_DISCONNECTED:
        if (!s_ethernet_recovery_in_progress.load(std::memory_order_acquire))
            s_last_physical_link_down_us.store(esp_timer_get_time(), std::memory_order_relaxed);
        [[fallthrough]];
    case ETHERNET_EVENT_STOP:
        s_ethernet_connected.store(false);
        update_ethernet_byte_time(false);
        ptp_invalidate_service();
        s_first_ntp_input_us.store(0, std::memory_order_relaxed);
        s_last_ntp_response_us.store(0, std::memory_order_relaxed);
        if (mqttEnabled)
        {
            mqtt_note_ethernet_disconnected();
        }
        if (debugEnabled)
        {
            ESP_LOGW(TAG, "Ethernet %s", event == ETHERNET_EVENT_STOP ? "driver stopped" : "link disconnected");
        }
        xEventGroupClearBits(s_net_event_group, ETH_CONNECTED_BIT | ETH_GOT_IP_BIT | ETH_GOT_IP6_BIT | ETH_GOT_ROUTABLE_IP6_BIT);
        clear_network_addresses();
        display_line(1, event == ETHERNET_EVENT_STOP ? "Ethernet stopped" : "Ethernet disconnect");
        display_line(3, "");
        break;
    default:
        break;
    }
}

static void ethernet_ip_event_handler(void *, esp_event_base_t, int32_t event, void *event_data)
{
    if (event_data == nullptr)
        return;

    switch (event)
    {
    case IP_EVENT_ETH_GOT_IP:
    {
        const auto &info = *static_cast<ip_event_got_ip_t *>(event_data);
        if (info.esp_netif != s_eth_netif)
            break;
        if (!IPV4_ENABLED)
            break;
        s_ipv4_ever_acquired.store(true, std::memory_order_relaxed);
        set_network_ipv4_address(info.ip_info.ip, info.ip_info.netmask);
        if (mqttEnabled)
        {
            if (s_mqtt_has_connected.load(std::memory_order_acquire) && !s_mqtt_connected.load(std::memory_order_acquire))
                s_mqtt_disconnected_since_us.store(esp_timer_get_time(), std::memory_order_release);
        }
        if (debugEnabled)
        {
            ESP_LOGI(TAG,
                     "Ethernet IPv4 acquired: ip=" IPSTR ", mask=" IPSTR ", gw=" IPSTR,
                     IP2STR(&info.ip_info.ip),
                     IP2STR(&info.ip_info.netmask),
                     IP2STR(&info.ip_info.gw));
        }
        xEventGroupSetBits(s_net_event_group, ETH_GOT_IP_BIT);
        display_selected_ip_address(static_cast<int>(time(nullptr) % 10));
        break;
    }
    case IP_EVENT_GOT_IP6:
    {
        const auto &info = *static_cast<ip_event_got_ip6_t *>(event_data);
        if (info.esp_netif != s_eth_netif || !IPV6_ENABLED)
            break;
        const bool routable_ipv6_acquired = set_network_ipv6_address(info.ip6_info.ip);
        refresh_network_ipv6_addresses();
        if (mqttEnabled)
        {
            if (s_mqtt_has_connected.load(std::memory_order_acquire) && !s_mqtt_connected.load(std::memory_order_acquire))
                s_mqtt_disconnected_since_us.store(esp_timer_get_time(), std::memory_order_release);
        }
        if (debugEnabled)
        {
            const network_address_snapshot_t addresses = get_network_address_snapshot();
            ESP_LOGI(TAG,
                     "Ethernet IPv6 acquired: %s",
                     routable_ipv6_acquired ? addresses.ipv6 : "link-local address");
        }
        xEventGroupSetBits(s_net_event_group, ETH_GOT_IP6_BIT);
        if (routable_ipv6_acquired)
            xEventGroupSetBits(s_net_event_group, ETH_GOT_ROUTABLE_IP6_BIT);
        display_selected_ip_address(static_cast<int>(time(nullptr) % 10));
        break;
    }
    case IP_EVENT_ETH_LOST_IP:
        if (static_cast<ip_event_got_ip_t *>(event_data)->esp_netif != s_eth_netif)
            break;
        if (debugEnabled)
        {
            ESP_LOGW(TAG, "Ethernet lost IPv4 address");
        }
        xEventGroupClearBits(s_net_event_group, ETH_GOT_IP_BIT);
        clear_network_ipv4_address();
        display_line(1, "Ethernet lost IP");
        display_selected_ip_address(static_cast<int>(time(nullptr) % 10));
        break;
    default:
        break;
    }
}

// Apply the optional static IP address configuration from ESP32TimeServerSettings.h.
// When StaticIPAddress is empty this is a no-op and the Ethernet interface falls back
// to DHCP (the default behaviour). Returns true when a static IP was applied, false otherwise.
static bool configure_static_ip()
{
    if (!IPV4_ENABLED)
        return false;
    const auto &network = webui::effective_network();
    const char *const StaticIPAddress = network.get(webui::NetworkField::ipv4);
    const char *const Gateway = network.get(webui::NetworkField::gateway);
    const char *const SubnetMask = network.get(webui::NetworkField::subnet);
    const char *const PrimaryDNS = network.get(webui::NetworkField::primary_dns);
    const char *const SecondaryDNS = network.get(webui::NetworkField::secondary_dns);
    // An empty StaticIPAddress means DHCP should be used - nothing to do here
    if (StaticIPAddress[0] == '\0')
        return false;

    esp_netif_ip_info_t ip_info{};
    if (esp_netif_str_to_ip4(StaticIPAddress, &ip_info.ip) != ESP_OK)
    {
        ESP_LOGE(TAG, "Configured StaticIPAddress is invalid: %s", StaticIPAddress);
        return false;
    }
    if (esp_netif_str_to_ip4(Gateway, &ip_info.gw) != ESP_OK)
    {
        ESP_LOGE(TAG, "Configured Gateway is invalid: %s", Gateway);
        return false;
    }
    if (esp_netif_str_to_ip4(SubnetMask, &ip_info.netmask) != ESP_OK)
    {
        ESP_LOGE(TAG, "Configured SubnetMask is invalid: %s", SubnetMask);
        return false;
    }

    esp_netif_dns_info_t dns1{}, dns2{};
    dns1.ip.type = ESP_IPADDR_TYPE_V4;
    dns2.ip.type = ESP_IPADDR_TYPE_V4;
    if (PrimaryDNS[0] != '\0')
    {
        if (esp_netif_str_to_ip4(PrimaryDNS, &dns1.ip.u_addr.ip4) != ESP_OK)
        {
            ESP_LOGE(TAG, "Configured PrimaryDNS is invalid: %s", PrimaryDNS);
            return false;
        }
    }
    if (SecondaryDNS[0] != '\0')
    {
        if (esp_netif_str_to_ip4(SecondaryDNS, &dns2.ip.u_addr.ip4) != ESP_OK)
        {
            ESP_LOGE(TAG, "Configured SecondaryDNS is invalid: %s", SecondaryDNS);
            return false;
        }
    }

    const esp_err_t dhcp_result = esp_netif_dhcpc_stop(s_eth_netif);
    if (dhcp_result != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STOPPED)
        ESP_ERROR_CHECK(dhcp_result);
    ESP_ERROR_CHECK(esp_netif_set_ip_info(s_eth_netif, &ip_info));
    // ESP-IDF rejects the zero address left by an omitted DNS setting.
    if (PrimaryDNS[0] != '\0')
        ESP_ERROR_CHECK(esp_netif_set_dns_info(s_eth_netif, ESP_NETIF_DNS_MAIN, &dns1));
    if (SecondaryDNS[0] != '\0')
        ESP_ERROR_CHECK(esp_netif_set_dns_info(s_eth_netif, ESP_NETIF_DNS_BACKUP, &dns2));

    if (debugEnabled)
    {
        ESP_LOGI(TAG,
                 "Static IP configuration applied: ip=%s, mask=%s, gw=%s",
                 StaticIPAddress, SubnetMask, Gateway);
    }
    return true;
}

static void attach_ethernet_network()
{
    if (L2_ONLY)
    {
        ESP_ERROR_CHECK(esp_eth_update_input_path_info(s_eth_handle, ntp_ethernet_input, nullptr));
        return;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    const esp_netif_config_t netif_config = ESP_NETIF_DEFAULT_ETH();
    s_eth_netif = esp_netif_new(&netif_config);
    ESP_ERROR_CHECK(s_eth_netif != nullptr ? ESP_OK : ESP_ERR_NO_MEM);
    esp_eth_netif_glue_handle_t glue = esp_eth_new_netif_glue(s_eth_handle);
    ESP_ERROR_CHECK(glue != nullptr ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(esp_netif_attach(s_eth_netif, glue));
    const char *const HostName = webui::effective_network().get(webui::NetworkField::host);
    ESP_ERROR_CHECK(esp_netif_set_hostname(s_eth_netif, HostName));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, ethernet_ip_event_handler, nullptr));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_LOST_IP, ethernet_ip_event_handler, nullptr));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_GOT_IP6, ethernet_ip_event_handler, nullptr));

    // Configure static addressing before link-up so DHCP cannot race it.
    configure_static_ip();
}

#if CONFIG_IDF_TARGET_ESP32S31
static esp_err_t yt8531_phy_init(esp_eth_handle_t handle)
{
    constexpr uint32_t CHIP_CONFIG = 0xA001;
    constexpr uint32_t RGMII_CONFIG = 0xA003;

    bool autonegotiation = true;
    esp_err_t error = esp_eth_ioctl(handle, ETH_CMD_S_AUTONEGO, &autonegotiation);
    if (error != ESP_OK)
    {
        ESP_LOGE(TAG, "YT8531 autonegotiation setup failed: %s", esp_err_to_name(error));
        return error;
    }

    const auto modify = [handle](uint32_t address, uint32_t clear_mask, uint32_t set_mask) -> esp_err_t
    {
        constexpr uint32_t EXT_ADDRESS_REGISTER = 0x1E;
        constexpr uint32_t EXT_DATA_REGISTER = 0x1F;
        uint32_t value = address;
        esp_eth_phy_reg_rw_data_t access{};
        access.reg_value_p = &value;
        access.reg_addr = EXT_ADDRESS_REGISTER;
        esp_err_t result = esp_eth_ioctl(handle, ETH_CMD_WRITE_PHY_REG, &access);
        if (result != ESP_OK)
            return result;
        access.reg_addr = EXT_DATA_REGISTER;
        result = esp_eth_ioctl(handle, ETH_CMD_READ_PHY_REG, &access);
        if (result != ESP_OK)
            return result;
        value = (value & ~clear_mask) | set_mask;
        return esp_eth_ioctl(handle, ETH_CMD_WRITE_PHY_REG, &access);
    };

    error = modify(CHIP_CONFIG, 0, 1U << 8);
    if (error != ESP_OK)
    {
        ESP_LOGE(TAG, "YT8531 RX delay setup failed: %s", esp_err_to_name(error));
        return error;
    }
    error = modify(RGMII_CONFIG, 0xFFU, 0xDDU);
    if (error != ESP_OK)
    {
        ESP_LOGE(TAG, "YT8531 TX delay setup failed: %s", esp_err_to_name(error));
        return error;
    }
    ESP_LOGI(TAG, "YT8531 RGMII delays and autonegotiation configured");
    return ESP_OK;
}

#endif
static void start_ethernet_driver()
{
    const esp_err_t event_loop_result = esp_event_loop_create_default();
    if (event_loop_result != ESP_ERR_INVALID_STATE)
        ESP_ERROR_CHECK(event_loop_result);

    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    mac_config.sw_reset_timeout_ms = 1000;
    mac_config.rx_task_stack_size = 4096;
    eth_esp32_emac_config_t emac_config = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    emac_config.smi_gpio.mdc_num = EthernetMDCGPIO;
    emac_config.smi_gpio.mdio_num = EthernetMDIOGPIO;
#if CONFIG_IDF_TARGET_ESP32P4
    emac_config.interface = EMAC_DATA_INTERFACE_RMII;
    emac_config.clock_config.rmii.clock_mode = EMAC_CLK_EXT_IN;
    emac_config.clock_config.rmii.clock_gpio = EthernetRMIIClockGPIO;
    emac_config.emac_dataif_gpio.rmii.tx_en_num = EthernetRMIITXEnableGPIO;
    emac_config.emac_dataif_gpio.rmii.txd0_num = EthernetRMIITX0GPIO;
    emac_config.emac_dataif_gpio.rmii.txd1_num = EthernetRMIIT1GPIO;
    emac_config.emac_dataif_gpio.rmii.crs_dv_num = EthernetRMIICRSDVGPIO;
    emac_config.emac_dataif_gpio.rmii.rxd0_num = EthernetRMIIRX0GPIO;
    emac_config.emac_dataif_gpio.rmii.rxd1_num = EthernetRMIIRX1GPIO;
#elif CONFIG_IDF_TARGET_ESP32S31
    emac_config.interface = EMAC_DATA_INTERFACE_RGMII;
    emac_config.clock_config.rgmii.clock_rx_gpio = EthernetRGMIIRXClockGPIO;
    emac_config.clock_config.rgmii.clock_tx_gpio = EthernetRGMIITXClockGPIO;
    emac_config.clock_config.rgmii.clock_phy_ref_gpio = EthernetRGMIIPHYRefClockGPIO;
    emac_config.emac_dataif_gpio.rgmii.tx_ctl_num = EthernetRGMIITXControlGPIO;
    emac_config.emac_dataif_gpio.rgmii.txd0_num = EthernetRGMIITX0GPIO;
    emac_config.emac_dataif_gpio.rgmii.txd1_num = EthernetRGMIITX1GPIO;
    emac_config.emac_dataif_gpio.rgmii.txd2_num = EthernetRGMIITX2GPIO;
    emac_config.emac_dataif_gpio.rgmii.txd3_num = EthernetRGMIITX3GPIO;
    emac_config.emac_dataif_gpio.rgmii.rx_ctl_num = EthernetRGMIIRXControlGPIO;
    emac_config.emac_dataif_gpio.rgmii.rxd0_num = EthernetRGMIIRX0GPIO;
    emac_config.emac_dataif_gpio.rgmii.rxd1_num = EthernetRGMIIRX1GPIO;
    emac_config.emac_dataif_gpio.rgmii.rxd2_num = EthernetRGMIIRX2GPIO;
    emac_config.emac_dataif_gpio.rgmii.rxd3_num = EthernetRGMIIRX3GPIO;
#endif
    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emac_config, &mac_config);
    ESP_ERROR_CHECK(mac != nullptr ? ESP_OK : ESP_ERR_NO_MEM);

    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.phy_addr = EthernetPHYAddress;
    phy_config.reset_gpio_num = EthernetPHYResetGPIO;
    // IDF 6 supports both board PHYs through its IEEE 802.3 driver.
    esp_eth_phy_t *phy = esp_eth_phy_new_generic(&phy_config);
    ESP_ERROR_CHECK(phy != nullptr ? ESP_OK : ESP_ERR_NO_MEM);
    const esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(mac, phy);
    ESP_ERROR_CHECK(esp_eth_driver_install(&eth_config, &s_eth_handle));
#if CONFIG_IDF_TARGET_ESP32S31
    ESP_ERROR_CHECK(yt8531_phy_init(s_eth_handle));
#endif

    attach_ethernet_network();
    // Netif glue must bring the interface up before our handler creates IPv6 link-local.
    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, ethernet_event_handler, nullptr));
    ESP_ERROR_CHECK(esp_eth_start(s_eth_handle));
    ESP_ERROR_CHECK(log_active_ethernet_mac());
}

// Open for business needs one acquired address in an enabled IP version (an IPv6 link-local address is
// sufficient; ULA/GUA are preferred automatically when they arrive later). L2-only needs only the link.
// Once seen, a later loss does not re-block startup.
static void wait_for_startup_ethernet_readiness()
{
    if (L2_ONLY)
    {
        xEventGroupWaitBits(s_net_event_group, ETH_CONNECTED_BIT, pdFALSE, pdFALSE, portMAX_DELAY);
        return;
    }

    const auto PreferIPvX = webui::effective_ip_mode();
    const EventBits_t acquired = PreferIPvX == 1   ? ETH_GOT_IP_BIT
                                 : PreferIPvX == 2 ? ETH_GOT_IP6_BIT
                                                   : ETH_GOT_IP_BIT | ETH_GOT_IP6_BIT;
    for (;;)
    {
        const EventBits_t bits = xEventGroupGetBits(s_net_event_group);
        if ((bits & acquired) != 0)
            return;
        // Link-local addresses may become valid without an IP event, so poll while the link is up.
        if ((bits & ETH_CONNECTED_BIT) != 0)
            refresh_network_ipv6_addresses();
        xEventGroupWaitBits(s_net_event_group, acquired, pdFALSE, pdFALSE, pdMS_TO_TICKS(100));
    }
}

static void setup_ethernet()
{
    if (s_net_event_group == nullptr)
        s_net_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(s_net_event_group != nullptr ? ESP_OK : ESP_ERR_NO_MEM);

    clear_network_addresses();
    xEventGroupClearBits(s_net_event_group, ETH_CONNECTED_BIT | ETH_GOT_IP_BIT | ETH_GOT_IP6_BIT | ETH_GOT_ROUTABLE_IP6_BIT);

    if (debugEnabled)
    {
        ESP_LOGI(TAG,
                 "Starting native Ethernet with phy_addr=%d, mdc=%d, mdio=%d, reset=%d",
                 EthernetPHYAddress, EthernetMDCGPIO, EthernetMDIOGPIO, EthernetPHYResetGPIO);
    }

    start_ethernet_driver();
    s_webui_ethernet_initialized.store(true, std::memory_order_release);

    s_hardware_ntp_transmit_mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(s_hardware_ntp_transmit_mutex != nullptr ? ESP_OK : ESP_ERR_NO_MEM);
    if (!L2_ONLY && (!ntp_cache_init() ||
                     (s_hardware_ntp_request_queue = xQueueCreate(HARDWARE_NTP_REQUEST_QUEUE_DEPTH, sizeof(hardware_ntp_request_t))) == nullptr ||
                     (s_hardware_ntp_request_buffer_queue = xQueueCreate(HARDWARE_NTP_REQUEST_BUFFER_COUNT, sizeof(uint8_t *))) == nullptr ||
                     !initialize_hardware_ntp_request_buffers() ||
                     xTaskCreatePinnedToCore(ntp_cache_purge_task, "ntp_cache_purge", NTP_Cache_Purge_Task_Stack_Size, nullptr, 5, &s_ntp_cache_purge_task_handle, tskNO_AFFINITY) != pdPASS ||
                     xTaskCreatePinnedToCore(hardware_ntp_server_task, "hardware_ntp", Hardware_NTP_Server_Task_Stack_Size, nullptr, 17, &s_hardware_ntp_server_task_handle, 1) != pdPASS)) // do not change the task priority higher than 17 causes conflicts with other mechanisms
    {
        ESP_LOGE(TAG, "Unable to initialize hardware NTP serving");
        deinitialize_hardware_ntp_server();
    }
    if (!configure_hardware_timestamps())
    {
        ESP_LOGE(TAG, "Unable to configure Ethernet hardware timestamping");
    }

    if (debugEnabled)
    {
        const char *const StaticIPAddress = webui::effective_network().get(webui::NetworkField::ipv4);
        const auto PreferIPvX = webui::effective_ip_mode();
        if (L2_ONLY)
            ESP_LOGI(TAG, "Waiting for L2 Ethernet link (IPv4 and IPv6 disabled)...");
        else
            ESP_LOGI(TAG,
                     "Waiting for Ethernet %s...",
                     PreferIPvX == 2              ? "IPv6 address"
                     : PreferIPvX == 1            ? (StaticIPAddress[0] != '\0' ? "static IPv4 address" : "DHCP IPv4 address")
                     : StaticIPAddress[0] != '\0' ? "static IPv4 or IPv6 address"
                                                  : "DHCP IPv4 or IPv6 address");
    }
    const bool ptp_policy_ready = !ptpL2AuthenticationEnabled || ptp_l2_auth_initialize();
    if (!ptp_policy_ready)
        ESP_LOGE(TAG, "PTP disabled by invalid authentication configuration; other services remain available");
    else if (!s_ptp_clock_ready.load(std::memory_order_acquire) || !start_ptp_l2_service())
    {
        ESP_LOGE(TAG, "Unable to start L2 PTP service");
        if (ptpL2ServerEnabled)
            controlled_restart("ptp_start_failed");
    }
    if (!L2_ONLY)
        if (!s_ptp_clock_ready.load(std::memory_order_acquire) || !start_ptp_l3_udp_service())
        {
            ESP_LOGE(TAG, "Unable to start UDP PTP service");
            if (ptpL3ServerEnabled)
                controlled_restart("ptp_l3_udp_start_failed");
        }
}

// Independent of GNSS/PPS so time acquisition proceeds without a network.
static void wait_for_ethernet_connection()
{
    wait_for_startup_ethernet_readiness();
    s_startup_network_gate_met.store(true, std::memory_order_release);
    if (debugEnabled)
    {
        const network_address_snapshot_t addresses = get_network_address_snapshot();
        ESP_LOGI(TAG, "Ethernet setup complete, current address: %s", addresses.selected[0] == '\0' ? "<none>" : addresses.selected);
    }
}

esp_err_t read_active_ethernet_mac(uint8_t mac[6])
{
    if (mac == nullptr)
    {
        ESP_LOGE(TAG, "Unable to read active Ethernet MAC: output buffer is null");
        return ESP_ERR_INVALID_ARG;
    }

    if (s_eth_handle == nullptr)
    {
        ESP_LOGE(TAG, "Unable to read active Ethernet MAC: Ethernet driver is not initialized");
        return ESP_ERR_INVALID_STATE;
    }

    const esp_err_t result = esp_eth_ioctl(s_eth_handle, ETH_CMD_G_MAC_ADDR, mac);
    if (result != ESP_OK)
    {
        ESP_LOGE(TAG, "Unable to read active Ethernet MAC: %s", esp_err_to_name(result));
    }
    return result;
}

void format_mac_address(const uint8_t mac[6], char *text, size_t text_size)
{
    std::snprintf(text, text_size, "%02X:%02X:%02X:%02X:%02X:%02X",
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

esp_err_t log_active_ethernet_mac()
{
    uint8_t mac[6]{};
    const esp_err_t result = read_active_ethernet_mac(mac);
    if (result != ESP_OK)
        return result;

    char mac_text[18]{};
    format_mac_address(mac, mac_text, sizeof(mac_text));
    ESP_LOGI(TAG, "Active Ethernet MAC: %s", mac_text);
    return ESP_OK;
}

static esp_err_t configure_mac_address()
{
    const char *const MACAddress = webui::effective_network().get(webui::NetworkField::mac);
    if (MACAddress[0] == '\0')
        return ESP_OK;

    uint8_t mac[6]{};
    if (!parse_mac_id_string(MACAddress, mac))
    {
        ESP_LOGE(TAG, "The configured Ethernet MAC address is invalid: %s", MACAddress);
        return ESP_ERR_INVALID_ARG;
    }

    if ((mac[0] & 0x01U) != 0 ||
        (mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | mac[5]) == 0)
    {
        ESP_LOGE(TAG, "The configured Ethernet MAC address must be a nonzero unicast address: %s", MACAddress);
        return ESP_ERR_INVALID_ARG;
    }

    const esp_err_t result = esp_iface_mac_addr_set(mac, ESP_MAC_ETH);
    if (result != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set Ethernet MAC to %s: %s", MACAddress, esp_err_to_name(result));
        return result;
    }

    if (debugEnabled)
    {
        ESP_LOGI(TAG, "Configured Ethernet MAC override: %s", MACAddress);
    }

    return ESP_OK;
}

// Notifies the startup task twice: once the driver, hardware clock and PTP services are initialized
// (GNSS setup may then begin) and again once the network connection is ready.
static void ethernet_setup_task(void *parameter)
{
    const auto startup_task = static_cast<TaskHandle_t>(parameter);
    ESP_ERROR_CHECK(configure_mac_address());
    display_line(1, "Connecting Ethernet");
    display_line(2, "");
    setup_ethernet();
    xTaskNotifyGive(startup_task);
    wait_for_ethernet_connection();
    display_selected_ip_address(static_cast<int>(time(nullptr) % 10));
    xTaskNotifyGive(startup_task);
    vTaskDelete(nullptr);
}

bool start_ethernet_setup_task(TaskHandle_t startup_task)
{
    if (xTaskCreatePinnedToCore(ethernet_setup_task,
                                "ethernet_setup",
                                Ethernet_Setup_Task_Stack_Size,
                                startup_task,
                                16,
                                nullptr,
                                tskNO_AFFINITY) == pdPASS)
        return true;

    ESP_LOGE(TAG, "Unable to start Ethernet setup task");
    return false;
}
