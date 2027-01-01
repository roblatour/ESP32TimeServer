// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Socket NTP server task and NTP service setup.
#include "custom/ntp/ntp_socket_server.h"
#include "custom/mqtt/mqtt_service.h"
#include "custom/net/ethernet.h"
#include "custom/net/network_addresses.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/determine_stack_sizes.h"
#include "custom/webui/webui.h"
#include "esp_chip_info.h"
#include "esp_log.h"
#include "esp_timer.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

static constexpr size_t NTP_SOCKET_BATCH_LIMIT = 16;

std::atomic<bool> s_ntp_server_ready{false};

// Serves standard IPv6 NTP client requests and returns the device’s current synchronized time.
// Also servers IPv4 NTP client requests that the IPv4 NTP-related traffic the hardware interception path rejects
static void ntp_server_task(void *parameter)
{
    TaskHandle_t startup_task = static_cast<TaskHandle_t>(parameter);
    int ipv4_socket = IPV4_ENABLED ? socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP) : -1;
    int ipv6_socket = IPV6_ENABLED ? socket(AF_INET6, SOCK_DGRAM, IPPROTO_UDP) : -1;
    int ipv6_link_local_socket = IPV6_ENABLED ? socket(AF_INET6, SOCK_DGRAM, IPPROTO_UDP) : -1;
    if ((IPV4_ENABLED && ipv4_socket < 0) || (IPV6_ENABLED && ipv6_socket < 0))
    {
        if (debugEnabled)
        {
            ESP_LOGE(TAG, "Unable to create NTP UDP sockets: errno %d", errno);
        }
        if (ipv4_socket >= 0)
            closesocket(ipv4_socket);
        if (ipv6_socket >= 0)
            closesocket(ipv6_socket);
        if (ipv6_link_local_socket >= 0)
            closesocket(ipv6_link_local_socket);
        if (startup_task != nullptr)
            xTaskNotifyGive(startup_task);
        vTaskDelete(nullptr);
        return;
    }

    struct sockaddr_in ipv4_listen_addr{};
    ipv4_listen_addr.sin_family = AF_INET;
    ipv4_listen_addr.sin_port = htons(NTP_PORT);
    ipv4_listen_addr.sin_addr.s_addr = htonl(INADDR_ANY);

    int ipv6_only = 1;
    int reuse_address = 1;
    if ((IPV4_ENABLED && bind(ipv4_socket, reinterpret_cast<struct sockaddr *>(&ipv4_listen_addr), sizeof(ipv4_listen_addr)) != 0) ||
        (IPV6_ENABLED &&
         (setsockopt(ipv6_socket, IPPROTO_IPV6, IPV6_V6ONLY, &ipv6_only, sizeof(ipv6_only)) != 0 ||
          setsockopt(ipv6_socket, SOL_SOCKET, SO_REUSEADDR, &reuse_address, sizeof(reuse_address)) != 0)))
    {
        if (debugEnabled)
        {
            ESP_LOGE(TAG, "Unable to configure NTP UDP sockets: errno %d", errno);
        }
        closesocket(ipv4_socket);
        closesocket(ipv6_socket);
        if (ipv6_link_local_socket >= 0)
            closesocket(ipv6_link_local_socket);
        if (startup_task != nullptr)
            xTaskNotifyGive(startup_task);
        vTaskDelete(nullptr);
        return;
    }

    if (IPV6_ENABLED)
    {
        struct sockaddr_in6 ipv6_listen_addr{};
        ipv6_listen_addr.sin6_family = AF_INET6;
        ipv6_listen_addr.sin6_port = htons(NTP_PORT);
        ipv6_listen_addr.sin6_addr = in6addr_any;
        if (bind(ipv6_socket, reinterpret_cast<struct sockaddr *>(&ipv6_listen_addr), sizeof(ipv6_listen_addr)) != 0)
        {
            if (debugEnabled)
            {
                ESP_LOGE(TAG, "Unable to bind IPv6 NTP UDP socket: errno %d", errno);
            }
            if (ipv4_socket >= 0)
                closesocket(ipv4_socket);
            closesocket(ipv6_socket);
            if (ipv6_link_local_socket >= 0)
                closesocket(ipv6_link_local_socket);
            if (startup_task != nullptr)
                xTaskNotifyGive(startup_task);
            vTaskDelete(nullptr);
            return;
        }
    }

    esp_ip6_addr_t link_local_address{};
    if (!IPV6_ENABLED)
        ipv6_link_local_socket = -1;
    else if (ipv6_link_local_socket < 0 ||
             setsockopt(ipv6_link_local_socket, IPPROTO_IPV6, IPV6_V6ONLY, &ipv6_only, sizeof(ipv6_only)) != 0 ||
             setsockopt(ipv6_link_local_socket, SOL_SOCKET, SO_REUSEADDR, &reuse_address, sizeof(reuse_address)) != 0 ||
             esp_netif_get_ip6_linklocal(s_eth_netif, &link_local_address) != ESP_OK)
    {
        if (debugEnabled)
        {
            ESP_LOGW(TAG, "IPv6 link-local NTP listener unavailable: errno %d", errno);
        }
        if (ipv6_link_local_socket >= 0)
            closesocket(ipv6_link_local_socket);
        ipv6_link_local_socket = -1;
    }
    else
    {
        struct sockaddr_in6 ipv6_link_local_listen_addr{};
        ipv6_link_local_listen_addr.sin6_family = AF_INET6;
        ipv6_link_local_listen_addr.sin6_port = htons(NTP_PORT);
        memcpy(&ipv6_link_local_listen_addr.sin6_addr, link_local_address.addr, sizeof(ipv6_link_local_listen_addr.sin6_addr));
        ipv6_link_local_listen_addr.sin6_scope_id = esp_netif_get_netif_impl_index(s_eth_netif);
        if (bind(ipv6_link_local_socket,
                 reinterpret_cast<struct sockaddr *>(&ipv6_link_local_listen_addr),
                 sizeof(ipv6_link_local_listen_addr)) != 0)
        {
            if (debugEnabled)
            {
                ESP_LOGW(TAG, "IPv6 link-local NTP listener unavailable: errno %d", errno);
            }
            closesocket(ipv6_link_local_socket);
            ipv6_link_local_socket = -1;
        }
    }

    s_ntp_server_ready.store(true, std::memory_order_release);
    if (startup_task != nullptr)
        xTaskNotifyGive(startup_task);

    for (;;)
    {
        fd_set read_fds;
        FD_ZERO(&read_fds);
        if (ipv4_socket >= 0)
            FD_SET(ipv4_socket, &read_fds);
        if (ipv6_socket >= 0)
            FD_SET(ipv6_socket, &read_fds);
        if (ipv6_link_local_socket >= 0)
            FD_SET(ipv6_link_local_socket, &read_fds);
        struct timeval timeout{};
        timeout.tv_sec = 1;
        int max_socket = ipv4_socket >= 0 ? ipv4_socket : ipv6_socket;
        if (ipv6_socket > max_socket)
            max_socket = ipv6_socket;
        if (ipv6_link_local_socket >= 0 && ipv6_link_local_socket > max_socket)
            max_socket = ipv6_link_local_socket;
        int ready = select(max_socket + 1, &read_fds, nullptr, nullptr, &timeout);
        if (ready < 0)
        {
            if (debugEnabled)
            {
                ESP_LOGW(TAG, "NTP socket select failed: errno %d", errno);
            }
            if (calculateStackSizesEnabled)
                report_current_task_stack_usage(NTP_Server);

            continue;
        }
        if (ready == 0)
            continue;

        static uint8_t next_socket = 0;
        const int sockets[] = {ipv4_socket, ipv6_socket, ipv6_link_local_socket};
        const size_t socket_count = sizeof(sockets) / sizeof(sockets[0]);
        uint8_t start_socket = next_socket;

        for (size_t offset = 0; offset < socket_count; ++offset)
        {
            size_t index = (start_socket + offset) % socket_count;
            int sock = sockets[index];
            if (sock < 0 || !FD_ISSET(sock, &read_fds))
            {
                if (calculateStackSizesEnabled)
                    report_current_task_stack_usage(NTP_Server);

                continue;
            }

            next_socket = static_cast<uint8_t>((index + 1) % socket_count);
            for (size_t batch_count = 0; batch_count < NTP_SOCKET_BATCH_LIMIT; ++batch_count)
            {
                uint8_t request[NTP_MAX_PACKET_SIZE + 1];
                uint8_t reply[NTP_MAX_PACKET_SIZE] = {};
                struct sockaddr_storage source_addr{};
                socklen_t source_addr_len = sizeof(source_addr);
                int len = recvfrom(sock, request, sizeof(request), MSG_DONTWAIT,
                                   reinterpret_cast<struct sockaddr *>(&source_addr), &source_addr_len);
                if (len < 0)
                {
                    if (errno == EAGAIN || errno == EWOULDBLOCK)
                    {
                        if (calculateStackSizesEnabled)
                            report_current_task_stack_usage(NTP_Server);

                        break;
                    }
                    if (debugEnabled)
                    {
                        ESP_LOGW(TAG, "recvfrom failed: errno %d", errno);
                    }
                    if (calculateStackSizesEnabled)
                        report_current_task_stack_usage(NTP_Server);

                    break;
                }

                if (!ntpServerEnabled)
                    continue;
                uint64_t receive_time = get_disciplined_time_in_ntp64_format();
                if (receive_time == 0)
                {
                    s_last_ntp_timing_drop_us.store(esp_timer_get_time(), std::memory_order_relaxed);
                    continue;
                }
                if (len < static_cast<int>(NTP_PACKET_SIZE) || len > static_cast<int>(NTP_MAX_PACKET_SIZE))
                {
                    if (mqttEnabled)
                    {
                        s_ntp_invalid_requests.fetch_add(1, std::memory_order_relaxed);
                        if (ntpAuthenticationEnabled && len > static_cast<int>(NTP_PACKET_SIZE) && ((request[0] >> 3) & 0x07) == 4)
                            s_ntp_authenticated_invalid_requests.fetch_add(1, std::memory_order_relaxed);
                        else
                            s_ntp_unauthenticated_invalid_requests.fetch_add(1, std::memory_order_relaxed);
                        s_ntp_requests_this_second.fetch_add(1, std::memory_order_relaxed);
                    }
                    if (calculateStackSizesEnabled)
                        report_current_task_stack_usage(NTP_Server);

                    continue;
                }

                uint8_t ntp_version = (request[0] >> 3) & 0x07;
                uint8_t ntp_mode = request[0] & 0x07;
                if (ntp_version < 3 || ntp_version > 4 || ntp_mode != 3)
                {
                    if (mqttEnabled)
                    {
                        s_ntp_invalid_requests.fetch_add(1, std::memory_order_relaxed);
                        if (ntpAuthenticationEnabled && len > static_cast<int>(NTP_PACKET_SIZE) && ntp_version == 4)
                            s_ntp_authenticated_invalid_requests.fetch_add(1, std::memory_order_relaxed);
                        else
                            s_ntp_unauthenticated_invalid_requests.fetch_add(1, std::memory_order_relaxed);
                        s_ntp_requests_this_second.fetch_add(1, std::memory_order_relaxed);
                    }
                    if (calculateStackSizesEnabled)
                        report_current_task_stack_usage(NTP_Server);

                    continue;
                }

                uint32_t authentication_key_id = 0;
                const ntp_auth_result_t authentication_result =
                    ntpAuthenticationEnabled ? ntp_auth_verify_request(request, static_cast<size_t>(len), ntp_version, &authentication_key_id) : ntp_auth_result_t::unauthenticated;
                if (authentication_result != ntp_auth_result_t::unauthenticated && authentication_result != ntp_auth_result_t::valid)
                {
                    if (mqttEnabled)
                    {
                        s_ntp_invalid_requests.fetch_add(1, std::memory_order_relaxed);
                        if (ntp_version == 4 && authentication_result != ntp_auth_result_t::authentication_required)
                            s_ntp_authenticated_invalid_requests.fetch_add(1, std::memory_order_relaxed);
                        else
                            s_ntp_unauthenticated_invalid_requests.fetch_add(1, std::memory_order_relaxed);
                        s_ntp_requests_this_second.fetch_add(1, std::memory_order_relaxed);
                    }
                    continue;
                }
                const bool authenticated_request = authentication_result == ntp_auth_result_t::valid;

                const bool internal_request = is_internal_ntp_client(source_addr);
                if (!s_ntp_external_responses_enabled.load(std::memory_order_acquire) && !internal_request)
                    continue;
                if (!internal_request && !admit_ntp_request())
                {
                    if (mqttEnabled)
                    {
                        s_ntp_requests_this_second.fetch_add(1, std::memory_order_relaxed);
                    }
                    continue;
                }

                struct NoteAcceptedRequest
                {
                    const sockaddr_storage &address;
                    uint8_t stratum = 0;
                    ~NoteAcceptedRequest()
                    {
                        webui::note_ntp_client(address, stratum);
                    }
                } note_accepted{source_addr};
                if (mqttEnabled)
                {
                    s_ntp_requests_this_second.fetch_add(1, std::memory_order_relaxed);
                    s_ntp_valid_requests.fetch_add(1, std::memory_order_relaxed);
                    if (authenticated_request)
                        s_ntp_authenticated_valid_requests.fetch_add(1, std::memory_order_relaxed);
                    else
                        s_ntp_unauthenticated_valid_requests.fetch_add(1, std::memory_order_relaxed);
                    mqtt_enqueue_ntp_request(source_addr);
                }
                const struct sockaddr_in *source_ipv4 = nullptr;
                const struct in6_addr *client_ipv6 = nullptr;
                ntp_client_record_t client_ipv4_record{};
                ntp_client_record_ipv6_t client_ipv6_record{};
                const uint64_t origin_cookie = read_ntp_timestamp(request, 32) != read_ntp_timestamp(request, 40)
                                                   ? read_ntp_timestamp(request, 24)
                                                   : 0;
                if (source_addr.ss_family == AF_INET)
                {
                    source_ipv4 = reinterpret_cast<const struct sockaddr_in *>(&source_addr);
                    ntp_cache_find(ntohl(source_ipv4->sin_addr.s_addr), origin_cookie, &client_ipv4_record);
                }
                else if (source_addr.ss_family == AF_INET6)
                {
                    client_ipv6 = &reinterpret_cast<const struct sockaddr_in6 *>(&source_addr)->sin6_addr;
                    ntp_cache_find_ipv6(client_ipv6, origin_cookie, &client_ipv6_record);
                }

                ntp_reply_status_t status = get_ntp_reply_status();
                note_accepted.stratum = status.stratum;
                if (mqttEnabled)
                {
                    if (status.gnss_synchronized && status.pps_disciplined)
                        s_ntp_responses_synchronized_and_disciplined.fetch_add(1, std::memory_order_relaxed);
                    if (!status.gnss_synchronized)
                        s_ntp_responses_gnss_unsynchronized.fetch_add(1, std::memory_order_relaxed);
                    if (!status.pps_disciplined)
                        s_ntp_responses_pps_undisciplined.fetch_add(1, std::memory_order_relaxed);
                }
                build_ntp_reply(request, reply, ntp_version, receive_time, status, true);
                const uint64_t client_receive_timestamp =
                    (static_cast<uint64_t>(request[32]) << 56) | (static_cast<uint64_t>(request[33]) << 48) |
                    (static_cast<uint64_t>(request[34]) << 40) | (static_cast<uint64_t>(request[35]) << 32) |
                    (static_cast<uint64_t>(request[36]) << 24) | (static_cast<uint64_t>(request[37]) << 16) |
                    (static_cast<uint64_t>(request[38]) << 8) | request[39];
                const uint64_t client_origin_timestamp =
                    (static_cast<uint64_t>(request[24]) << 56) | (static_cast<uint64_t>(request[25]) << 48) |
                    (static_cast<uint64_t>(request[26]) << 40) | (static_cast<uint64_t>(request[27]) << 32) |
                    (static_cast<uint64_t>(request[28]) << 24) | (static_cast<uint64_t>(request[29]) << 16) |
                    (static_cast<uint64_t>(request[30]) << 8) | request[31];
                const uint64_t client_transmit_timestamp =
                    (static_cast<uint64_t>(request[40]) << 56) | (static_cast<uint64_t>(request[41]) << 48) |
                    (static_cast<uint64_t>(request[42]) << 40) | (static_cast<uint64_t>(request[43]) << 32) |
                    (static_cast<uint64_t>(request[44]) << 24) | (static_cast<uint64_t>(request[45]) << 16) |
                    (static_cast<uint64_t>(request[46]) << 8) | request[47];
                const uint64_t previous_ipv4_t2 = client_ipv4_record.prev_t2;
                const uint64_t previous_ipv4_t3 = client_ipv4_record.prev_t3;
                const bool ipv4_interleaved_reply = source_ipv4 != nullptr && previous_ipv4_t2 != 0 &&
                                                    client_receive_timestamp != client_transmit_timestamp &&
                                                    client_origin_timestamp == previous_ipv4_t2;
                const bool ipv6_interleaved_reply = client_ipv6 != nullptr && client_ipv6_record.prev_t2 != 0 &&
                                                    client_receive_timestamp != client_transmit_timestamp &&
                                                    client_origin_timestamp == client_ipv6_record.prev_t2;
                const bool interleaved_reply = ipv4_interleaved_reply || ipv6_interleaved_reply;
                const uint64_t transmit_time = get_disciplined_time_in_ntp64_format();
                if (transmit_time == 0)
                {
                    s_last_ntp_timing_drop_us.store(esp_timer_get_time(), std::memory_order_relaxed);
                    continue;
                }
                if (interleaved_reply)
                {
                    write_ntp_timestamp(reply, 24, client_receive_timestamp);
                    write_ntp_timestamp(reply, 40, ipv4_interleaved_reply ? previous_ipv4_t3 : client_ipv6_record.prev_t3);
                }
                else
                {
                    write_ntp_timestamp(reply, 40, transmit_time);
                }

                size_t reply_length = NTP_PACKET_SIZE;
                if (authenticated_request && !ntp_auth_append_response(reply, sizeof(reply), &reply_length, authentication_key_id))
                    continue;
                if (!ntpServerEnabled)
                    continue;
                int sent = sendto(sock, reply, reply_length, 0, reinterpret_cast<struct sockaddr *>(&source_addr), source_addr_len);
                if (sent == static_cast<int>(reply_length))
                {
                    if (!internal_request)
                    {
                        s_last_ntp_response_us.store(esp_timer_get_time(), std::memory_order_relaxed);
                    }
                    if (source_ipv4 != nullptr)
                    {
                        ntp_cache_update(ntohl(source_ipv4->sin_addr.s_addr), receive_time, transmit_time);
                    }
                    else if (client_ipv6 != nullptr)
                    {
                        ntp_cache_update_ipv6(client_ipv6, receive_time, transmit_time);
                    }
                }
                if (mqttEnabled)
                {
                    if (sent == static_cast<int>(reply_length))
                        s_ntp_responses.fetch_add(1, std::memory_order_relaxed);
                }
                else
                {
                    (void)sent;
                }
                if (debugEnabled)
                {
                    char source_address[IP_ADDRESS_TEXT_SIZE] = "";
                    if (format_socket_address(source_addr, source_address, sizeof(source_address)))
                        ESP_LOGI(TAG, "NTP -> %s", source_address);
                }
                if (calculateStackSizesEnabled)
                    report_current_task_stack_usage(NTP_Server);
            }
            if (calculateStackSizesEnabled)
                report_current_task_stack_usage(NTP_Server);
        }
        if (calculateStackSizesEnabled)
            report_current_task_stack_usage(NTP_Server);
    }
    if (calculateStackSizesEnabled)
        report_current_task_stack_usage(NTP_Server);
}

void setup_NTP_symmetric_key_authentication()
{

    const bool available = ntp_auth_initialize();
    if (!ntpAuthenticationEnabled)
        return;
    if (available)
        ESP_LOGI(TAG, "NTP symmetric-key authentication is available");
    else
    {
        if (ntpAuthenticationRequired)
            ESP_LOGE(TAG, "NTP authentication is unavailable: authenticated-only policy rejects all requests");
        else
            ESP_LOGW(TAG, "NTP symmetric-key authentication is unavailable");
    }
    ESP_LOGI(TAG, "NTP authentication policy: %s", ntpAuthenticationRequired ? "authenticated-only" : "mixed");
}

static bool ntp_threshold_for_chip(const esp_chip_info_t &chip_info, uint32_t &threshold)
{
    if (chip_info.model == CHIP_ESP32P4)
    {
        threshold = chip_info.revision <= 103
                        ? NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32P4_ChipVersion1_3
                        : NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32P4_ChipVersion_above_1_3;
        return true;
    }
    if (chip_info.model == CHIP_ESP32S31)
    {
        threshold = NTP_Requests_Per_Second_Load_Shedding_Threshold_ESP32S31;
        return true;
    }
    return false;
}

void setup_ntp_server()
{

    if (L2_ONLY)
        return;
    setup_NTP_symmetric_key_authentication();

    // Revision numbers are comparable only within the same chip family.
    esp_chip_info_t chip_info{};
    esp_chip_info(&chip_info);
    ESP_ERROR_CHECK(ntp_threshold_for_chip(chip_info, NTP_Requests_Per_Second_Load_Shedding_Threshold)
                        ? ESP_OK
                        : ESP_ERR_NOT_SUPPORTED);

    if (debugEnabled)
    {
        ESP_LOGI(TAG, "NTP load shedding threshold set to %u requests per second", NTP_Requests_Per_Second_Load_Shedding_Threshold);
    }

    if (xTaskCreatePinnedToCore(ntp_server_task, "ntp_server", NTP_Server_Task_Stack_Size,
                                xTaskGetCurrentTaskHandle(), 20, nullptr, tskNO_AFFINITY) != pdPASS)
    {
        ESP_LOGE(TAG, "Unable to start NTP server");
        return;
    }

    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (!s_ntp_server_ready.load(std::memory_order_acquire))
    {
        ESP_LOGE(TAG, "NTP server did not become ready");
        return;
    }
}
