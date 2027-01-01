// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// PTP Layer 2 (IEEE 802.3) master service.
#include "custom/ptp/ptp_l2_service.h"
#include "custom/net/ethernet.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/ptp/ptp_common.h"
#include "custom/determine_stack_sizes.h"
#include "custom/webui/webui.h"
#include "esp_log.h"
#include "esp_timer.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

static constexpr size_t PTP_L2_FRAME_HEADER_SIZE = 14;

static constexpr size_t PTP_L2_HEADER_SIZE = 34;

static constexpr size_t PTP_L2_EVENT_SIZE = 44;

static constexpr size_t PTP_L2_ANNOUNCE_SIZE = 64;

static constexpr size_t PTP_L2_DELAY_RESP_SIZE = 54;

// Retain capacity for authentication even when it is initially disabled.
static constexpr size_t PTP_L2_RX_FRAME_SIZE = PTP_L2_FRAME_HEADER_SIZE + PTP_L2_ANNOUNCE_SIZE + PTP_L2_AUTH_TLV_SIZE;

static constexpr size_t PTP_L2_TX_FRAME_SIZE = PTP_L2_RX_FRAME_SIZE;

struct ptp_l2_received_frame_t
{
    uint8_t data[PTP_L2_RX_FRAME_SIZE];
    uint8_t length;
    eth_mac_time_t timestamp;
    uint32_t clock_generation;
    uint32_t service_generation;
};

static QueueHandle_t s_ptp_l2_queue = nullptr;

std::atomic<bool> s_ptp_l2_tx_healthy{true};

std::atomic<bool> s_ptp_l2_rx_healthy{true};

std::atomic<bool> s_ptp_l2_worker_ready{false};

static std::atomic<uint32_t> s_ptp_l2_policy_generation{0};

static bool ptp_l2_policy_current()
{
    const uint32_t generation = s_ptp_l2_policy_generation.load(std::memory_order_acquire);
    return !webui::ptp_policy_update_in_progress(webui::ptp_l2_service) && ptpL2ServerEnabled &&
           generation == webui::service_generation(webui::ptp_l2_service) &&
           !webui::ptp_policy_update_in_progress(webui::ptp_l2_service);
}

// Mutable selection state belongs to the worker; policy changes restart election.
static ptp::MasterSelection<ptpL2ForeignMasterCapacity> s_ptp_l2_master_selection{
    ptpL2MasterSelectionEnabled, ptpL2ForeignAnnounceTimeoutSeconds * 1000000LL,
    2000000LL << ptpL2LogAnnounceInterval};

static ptp::MasterDataset ptp_l2_local_master_dataset()
{
    ptp::MasterDataset dataset{};
    dataset.priority1 = static_cast<uint8_t>(ptpL2Priority1);
    dataset.priority2 = static_cast<uint8_t>(ptpL2Priority2);
    memcpy(dataset.identity, s_ptp_identity, sizeof(dataset.identity));
    return dataset;
}

static void ptp_l2_build_frame(uint8_t *frame, uint8_t type, uint16_t sequence, uint16_t message_size)
{
    memset(frame, 0, PTP_L2_FRAME_HEADER_SIZE);
    memcpy(frame, PTP_L2_MULTICAST_MAC, 6);
    memcpy(frame + 6, s_ptp_source_mac, 6);
    frame[12] = 0x88;
    frame[13] = 0xf7;
    const bool authenticated = (ptpL2AuthenticationEnabled || ptpL2AuthenticationRequired) && ptp_l2_auth_available();
    ptp_build_message(frame + PTP_L2_FRAME_HEADER_SIZE, type, sequence, message_size,
                      static_cast<uint8_t>(ptpL2Domain), static_cast<int8_t>(ptpL2LogSyncInterval),
                      static_cast<int8_t>(ptpL2LogAnnounceInterval), ptp_l2_local_master_dataset(), authenticated);
}

static bool ptp_l2_transmit(uint8_t *frame, size_t message_size, size_t capacity, eth_mac_time_t *timestamp = nullptr)
{
    if (!ptp_l2_policy_current() || capacity < PTP_L2_FRAME_HEADER_SIZE + PTP_L2_HEADER_SIZE ||
        frame[PTP_L2_FRAME_HEADER_SIZE + 4] != static_cast<uint8_t>(ptpL2Domain))
        return false;
    const bool authentication_enabled = ptpL2AuthenticationEnabled || ptpL2AuthenticationRequired;
    if (authentication_enabled)
    {
        if (!ptp_l2_auth_initialize())
            return false;
        if (ptpL2AuthenticationRequired && !ptp_l2_auth_available())
            return false;
        if (ptp_l2_auth_available() &&
            (capacity < PTP_L2_FRAME_HEADER_SIZE ||
             !ptp_l2_auth_append(frame + PTP_L2_FRAME_HEADER_SIZE, capacity - PTP_L2_FRAME_HEADER_SIZE, &message_size)))
            return false;
    }
    const uint32_t frame_size = static_cast<uint32_t>(std::max(60U, static_cast<unsigned>(PTP_L2_FRAME_HEADER_SIZE + message_size)));
    if (frame_size > capacity)
    {
        ESP_LOGE(TAG, "PTP L2 transmit buffer is too small");
        return false;
    }
    return ptp_l2_policy_current() &&
           authentication_enabled == (ptpL2AuthenticationEnabled || ptpL2AuthenticationRequired) &&
           frame[PTP_L2_FRAME_HEADER_SIZE + 4] == static_cast<uint8_t>(ptpL2Domain) &&
           ptp_transmit_raw(frame, frame_size, timestamp, ptp_l2_policy_current);
}

bool ptp_l2_receive_frame(const uint8_t *frame, uint32_t length, const eth_mac_time_t *timestamp)
{
    if (!ptpL2ServerEnabled)
        return false;
    if (length < PTP_L2_FRAME_HEADER_SIZE || frame[12] != 0x88 || frame[13] != 0xf7)
        return false;
    const uint32_t service_generation = webui::service_generation(webui::ptp_l2_service);
    if (webui::ptp_policy_update_in_progress(webui::ptp_l2_service))
        return true;
    if (length < PTP_L2_FRAME_HEADER_SIZE + PTP_L2_HEADER_SIZE || length > PTP_L2_RX_FRAME_SIZE ||
        s_ptp_l2_queue == nullptr || !s_ptp_l2_worker_ready.load(std::memory_order_acquire))
    {
        s_ptp_queue_drops.fetch_add(1, std::memory_order_relaxed);
        return true;
    }
    const uint32_t generation = s_ptp_clock_generation.load(std::memory_order_acquire);
    if ((generation & 1U) != 0 || !s_ptp_clock_ready.load(std::memory_order_acquire) ||
        s_ethernet_recovery_in_progress.load(std::memory_order_acquire))
        return true;
    ptp_l2_received_frame_t request{};
    request.clock_generation = generation;
    request.service_generation = service_generation;
    request.length = static_cast<uint8_t>(length);
    memcpy(request.data, frame, length);
    if (timestamp != nullptr)
        request.timestamp = *timestamp;
    if (webui::ptp_policy_update_in_progress(webui::ptp_l2_service) ||
        service_generation != webui::service_generation(webui::ptp_l2_service))
        return true;
    if (xQueueSend(s_ptp_l2_queue, &request, 0) != pdTRUE)
        s_ptp_queue_drops.fetch_add(1, std::memory_order_relaxed);
    return true;
}

static ptp::MessageKind ptp_l2_parse_received_frame(const uint8_t *frame, size_t length, ptp::ParsedMessage &parsed)
{
    const ptp::MessageKind kind = ptp::parse_l2_frame(frame, length, static_cast<uint8_t>(ptpL2Domain), s_ptp_identity, parsed,
                                                      ptpL2AuthenticationEnabled || ptpL2AuthenticationRequired);
    if ((ptpL2AuthenticationEnabled || ptpL2AuthenticationRequired) &&
        (kind == ptp::MessageKind::DelayRequest || kind == ptp::MessageKind::Announce))
    {
        const uint8_t *message = frame + PTP_L2_FRAME_HEADER_SIZE;
        const size_t message_length = (static_cast<size_t>(message[2]) << 8) | message[3];
        const ptp_l2_auth_result_t authentication = ptp_l2_auth_verify(message, message_length);
        if (authentication != ptp_l2_auth_result_t::valid && authentication != ptp_l2_auth_result_t::unauthenticated)
        {
            s_ptp_authentication_rejections.fetch_add(1, std::memory_order_relaxed);
            return ptp::MessageKind::Invalid;
        }
    }
    return kind;
}

static bool ptp_l2_service_qualified(int64_t now_us)
{
    return ptp_l2_policy_current() && ptp_time_qualified(ptpL2HoldoverDurationUs) && s_ptp_l2_tx_healthy.load(std::memory_order_acquire) &&
           s_ptp_l2_rx_healthy.load(std::memory_order_acquire) &&
           s_ptp_l2_master_selection.role(now_us) == ptp::SelectionRole::Master;
}

static void ptp_l2_service_task(void *parameter)
{
    (void)parameter;
    uint16_t sync_sequence = 0;
    uint16_t announce_sequence = 0;
    int64_t last_sync_us = 0;
    int64_t last_announce_us = 0;
    int64_t last_report_us = 0;
    uint32_t last_generation = s_ptp_clock_generation.load(std::memory_order_acquire);
    uint32_t last_service_generation = webui::service_generation(webui::ptp_l2_service);
    // Received PTP frames are dropped while the link, the PTP clock or an Ethernet recovery is unavailable, so the
    // ranked startup listening interval restarts when Announces can arrive again. Otherwise it could expire during
    // boot, a link outage or a recovery and the server would serve before requalifying a better master.
    bool receive_ready = ptpL2ServerEnabled && s_ethernet_connected.load(std::memory_order_acquire) &&
                         s_ptp_clock_ready.load(std::memory_order_acquire) &&
                         !s_ethernet_recovery_in_progress.load(std::memory_order_acquire);
    s_ptp_l2_master_selection.configure_before_start(ptpL2MasterSelectionEnabled,
                                                     ptpL2ForeignAnnounceTimeoutSeconds * 1000000LL,
                                                     2000000LL << ptpL2LogAnnounceInterval);
    s_ptp_l2_master_selection.reset(ptp_l2_local_master_dataset(), esp_timer_get_time());
    s_ptp_l2_policy_generation.store(last_service_generation, std::memory_order_release);
    for (;;)
    {
        ptp_l2_received_frame_t received{};
        const bool available = xQueueReceive(s_ptp_l2_queue, &received, pdMS_TO_TICKS(20)) == pdTRUE;
        const uint32_t generation = s_ptp_clock_generation.load(std::memory_order_acquire);
        const uint32_t service_generation = webui::service_generation(webui::ptp_l2_service);
        if (webui::ptp_policy_update_in_progress(webui::ptp_l2_service))
            continue;
        const bool ranked = ptpL2MasterSelectionEnabled;
        const int64_t follower_timeout_us = ptpL2FollowerTimeoutSeconds * 1000000LL;
        const int64_t sync_interval_us = 1000000LL << ptpL2LogSyncInterval;
        const int64_t announce_interval_us = 1000000LL << ptpL2LogAnnounceInterval;
        const int64_t foreign_timeout_us = ptpL2ForeignAnnounceTimeoutSeconds * 1000000LL;
        const auto dataset = ptp_l2_local_master_dataset();
        if (webui::ptp_policy_update_in_progress(webui::ptp_l2_service) ||
            service_generation != webui::service_generation(webui::ptp_l2_service))
            continue;
        const bool policy_changed = service_generation != last_service_generation;
        if (generation != last_generation || policy_changed)
        {
            last_service_generation = service_generation;
            receive_ready = false;
            last_generation = generation;
            last_sync_us = 0;
            last_announce_us = 0;
            portENTER_CRITICAL(&s_ptp_followers_mux);
            s_ptp_followers.clear_transport(0);
            portEXIT_CRITICAL(&s_ptp_followers_mux);
            if (policy_changed)
                s_ptp_l2_master_selection.configure_before_start(ranked, foreign_timeout_us,
                                                                 2 * announce_interval_us);
            if (ranked || policy_changed)
                s_ptp_l2_master_selection.reset(dataset, esp_timer_get_time());
            s_ptp_l2_policy_generation.store(service_generation, std::memory_order_release);
        }
        if (available &&
            ptp_l2_policy_current() && received.service_generation == service_generation)
        {
            ptp::ParsedMessage parsed{};
            const ptp::MessageKind kind = ptp_l2_parse_received_frame(received.data, received.length, parsed);
            const int64_t received_us = esp_timer_get_time();
            const bool current_generation = received.clock_generation ==
                                                s_ptp_clock_generation.load(std::memory_order_acquire) &&
                                            ptp_l2_policy_current();
            if (kind == ptp::MessageKind::Invalid)
                s_ptp_invalid_requests.fetch_add(1, std::memory_order_relaxed);
            // A current-generation frame proves reception has resumed; restart listening before acting on it.
            if (ranked && current_generation && !receive_ready)
            {
                s_ptp_l2_master_selection.reset(ptp_l2_local_master_dataset(), received_us);
                receive_ready = true;
            }
            if (kind == ptp::MessageKind::Announce && current_generation)
                s_ptp_l2_master_selection.observe(parsed.announce_dataset, parsed.source_port_identity, parsed.sequence_id,
                                                  parsed.log_announce_interval, received_us);
            if (kind == ptp::MessageKind::DelayRequest)
            {
                s_ptp_valid_requests.fetch_add(1, std::memory_order_relaxed);
                const bool timestamp_ok = received.timestamp.nanoseconds < 1000000000U &&
                                          timestamp_is_valid(&received.timestamp);
                if (!timestamp_ok)
                {
                    s_ptp_rx_timestamp_misses.fetch_add(1, std::memory_order_relaxed);
                    if (current_generation && ptpL2ServerEnabled &&
                        service_generation == webui::service_generation(webui::ptp_l2_service) &&
                        ptp_time_qualified(ptpL2HoldoverDurationUs))
                        s_ptp_l2_rx_healthy.store(false, std::memory_order_release);
                }
                if (timestamp_ok && current_generation && ptp_l2_service_qualified(received_us))
                {
                    ptp_clock_lock_t clock_lock;
                    if (clock_lock.locked && ptp_l2_service_qualified(esp_timer_get_time()) &&
                        received.clock_generation == s_ptp_clock_generation.load(std::memory_order_acquire))
                    {
                        portENTER_CRITICAL(&s_ptp_followers_mux);
                        if (s_ethernet_connected.load(std::memory_order_acquire) &&
                            received.clock_generation == s_ptp_clock_generation.load(std::memory_order_acquire) &&
                            ptp_l2_policy_current())
                            s_ptp_followers.observe(parsed.domain, parsed.source_port_identity, received_us, received.data + 6,
                                                    0, follower_timeout_us, ptpL2FollowerCapacity);
                        portEXIT_CRITICAL(&s_ptp_followers_mux);
                        uint8_t response[PTP_L2_TX_FRAME_SIZE]{};
                        ptp_l2_build_frame(response, 9, parsed.sequence_id, PTP_L2_DELAY_RESP_SIZE);
                        memcpy(response + PTP_L2_FRAME_HEADER_SIZE + 8, parsed.correction_field,
                               sizeof(parsed.correction_field));
                        const bool mapped = ptp_write_timestamp(response + PTP_L2_FRAME_HEADER_SIZE + 34, received.timestamp);
                        memcpy(response + PTP_L2_FRAME_HEADER_SIZE + 44, parsed.source_port_identity, 10);
                        if (mapped)
                        {
                            if (ptp_l2_transmit(response, PTP_L2_DELAY_RESP_SIZE, sizeof(response)))
                                s_ptp_delay_responses.fetch_add(1, std::memory_order_relaxed);
                            else if (ptpL2ServerEnabled &&
                                     service_generation == webui::service_generation(webui::ptp_l2_service))
                                s_ptp_l2_tx_healthy.store(false, std::memory_order_release);
                        }
                    }
                }
            }
        }

        const int64_t now_us = esp_timer_get_time();
        if (debugEnabled && now_us - last_report_us >= 60000000LL)
        {
            last_report_us = now_us;
            ESP_LOGI(TAG, "PTP L2: valid_requests=%lu invalid_frames=%lu queue_drops=%lu rx_timestamp_misses=%lu tx_timestamp_misses=%lu delay_responses=%lu auth_rejections=%lu selection_role=%u foreign_overflow=%lu unsupported_announces=%lu",
                     static_cast<unsigned long>(s_ptp_valid_requests.load(std::memory_order_relaxed)),
                     static_cast<unsigned long>(s_ptp_invalid_requests.load(std::memory_order_relaxed)),
                     static_cast<unsigned long>(s_ptp_queue_drops.load(std::memory_order_relaxed)),
                     static_cast<unsigned long>(s_ptp_rx_timestamp_misses.load(std::memory_order_relaxed)),
                     static_cast<unsigned long>(s_ptp_tx_timestamp_misses.load(std::memory_order_relaxed)),
                     static_cast<unsigned long>(s_ptp_delay_responses.load(std::memory_order_relaxed)),
                     static_cast<unsigned long>(s_ptp_authentication_rejections.load(std::memory_order_relaxed)),
                     static_cast<unsigned>(s_ptp_l2_master_selection.role(now_us)),
                     static_cast<unsigned long>(s_ptp_l2_master_selection.overflow_drops()),
                     static_cast<unsigned long>(s_ptp_l2_master_selection.unsupported_announces()));
        }

        const bool receive_now_ready = ptpL2ServerEnabled && s_ethernet_connected.load(std::memory_order_acquire) &&
                                       s_ptp_clock_ready.load(std::memory_order_acquire) &&
                                       !s_ethernet_recovery_in_progress.load(std::memory_order_acquire);
        if (ranked && receive_now_ready && !receive_ready)
            s_ptp_l2_master_selection.reset(ptp_l2_local_master_dataset(), now_us);
        receive_ready = receive_now_ready;
        // Gate on this worker's readiness view so service cannot start from a listening interval that elapsed while
        // reception was unavailable, even if readiness returns between the check above and qualification.
        const bool service_qualified = service_generation == webui::service_generation(webui::ptp_l2_service) &&
                                       (!ranked || receive_ready) && ptp_l2_service_qualified(now_us);
        if (calculateStackSizesEnabled)
            report_current_task_stack_usage(PTP_L2_Service);

        if (service_qualified)
            s_ptp_service_active.fetch_or(1U, std::memory_order_acq_rel);
        else
            s_ptp_service_active.fetch_and(static_cast<uint8_t>(~1U), std::memory_order_acq_rel);
        portENTER_CRITICAL(&s_ptp_followers_mux);
        if (service_qualified)
            s_ptp_followers.expire(now_us);
        else
            s_ptp_followers.clear_transport(0);
        portEXIT_CRITICAL(&s_ptp_followers_mux);
        if (!service_qualified)
            continue;

        if (now_us - last_sync_us >= sync_interval_us)
        {
            ptp_clock_lock_t clock_lock;
            if (!clock_lock.locked || !ptp_l2_service_qualified(esp_timer_get_time()))
                continue;
            last_sync_us = now_us;
            uint8_t frame[PTP_L2_TX_FRAME_SIZE]{};
            ptp_l2_build_frame(frame, 0, sync_sequence, PTP_L2_EVENT_SIZE);
            ptp_write_sync_origin(frame + PTP_L2_FRAME_HEADER_SIZE + 34);
            eth_mac_time_t egress{};
            const uint32_t generation = s_ptp_clock_generation.load(std::memory_order_acquire);
            const bool sent = (generation & 1U) == 0 && ptp_l2_transmit(frame, PTP_L2_EVENT_SIZE, sizeof(frame), &egress);
            struct timespec raw_now{};
            bool recent = false;
            if (sent && timestamp_is_valid(&egress) && clock_gettime(CLOCK_PTP_SYSTEM, &raw_now) == 0)
            {
                const int64_t age_ns = static_cast<int64_t>(raw_now.tv_sec) * 1000000000LL + raw_now.tv_nsec -
                                       (static_cast<int64_t>(egress.seconds) * 1000000000LL + egress.nanoseconds);
                recent = age_ns > -2000000LL && age_ns < 100000000LL;
            }
            if (recent &&
                generation == s_ptp_clock_generation.load(std::memory_order_acquire) &&
                ptp_l2_service_qualified(esp_timer_get_time()))
            {
                ptp_l2_build_frame(frame, 8, sync_sequence, PTP_L2_EVENT_SIZE);
                if (!ptp_write_timestamp(frame + PTP_L2_FRAME_HEADER_SIZE + 34, egress) ||
                    !ptp_l2_transmit(frame, PTP_L2_EVENT_SIZE, sizeof(frame)))
                {
                    if (ptpL2ServerEnabled && service_generation == webui::service_generation(webui::ptp_l2_service))
                    {
                        s_ptp_tx_timestamp_misses.fetch_add(1, std::memory_order_relaxed);
                        s_ptp_l2_tx_healthy.store(false, std::memory_order_release);
                    }
                }
            }
            else if (((generation & 1U) == 0 || sent) && ptpL2ServerEnabled &&
                     service_generation == webui::service_generation(webui::ptp_l2_service))
            {
                s_ptp_tx_timestamp_misses.fetch_add(1, std::memory_order_relaxed);
                s_ptp_l2_tx_healthy.store(false, std::memory_order_release);
            }
            ++sync_sequence;
        }
        if (now_us - last_announce_us >= announce_interval_us && ptp_l2_service_qualified(esp_timer_get_time()))
        {
            ptp_clock_lock_t clock_lock;
            if (!clock_lock.locked || !ptp_l2_service_qualified(esp_timer_get_time()))
                continue;
            last_announce_us = now_us;
            uint8_t frame[PTP_L2_TX_FRAME_SIZE]{};
            ptp_l2_build_frame(frame, 11, announce_sequence++, PTP_L2_ANNOUNCE_SIZE);
            if (!ptp_l2_transmit(frame, PTP_L2_ANNOUNCE_SIZE, sizeof(frame)) && ptpL2ServerEnabled &&
                service_generation == webui::service_generation(webui::ptp_l2_service))
                s_ptp_l2_tx_healthy.store(false, std::memory_order_release);
        }
    }
}

bool start_ptp_l2_service()
{
    const bool authentication_ready = ptp_l2_auth_initialize();
    if ((ptpL2AuthenticationEnabled || ptpL2AuthenticationRequired) && !authentication_ready)
    {
        ESP_LOGE(TAG, "PTP service disabled: authentication policy initialization failed; no unsigned fallback");
        return false;
    }
    const esp_eth_handle_t handle = s_eth_handle;
    esp_eth_mac_t *mac = nullptr;
    if (handle == nullptr || esp_eth_ioctl(handle, ETH_CMD_G_MAC_ADDR, s_ptp_source_mac) != ESP_OK ||
        esp_eth_get_mac_instance(handle, &mac) != ESP_OK || mac == nullptr ||
        mac->add_mac_filter(mac, const_cast<uint8_t *>(PTP_L2_MULTICAST_MAC)) != ESP_OK)
        return false;
    memcpy(s_ptp_identity, s_ptp_source_mac, 3);
    s_ptp_identity[3] = 0xff;
    s_ptp_identity[4] = 0xfe;
    memcpy(s_ptp_identity + 5, s_ptp_source_mac + 3, 3);
    s_ptp_l2_queue = xQueueCreate(ptpL2RequestQueueDepth, sizeof(ptp_l2_received_frame_t));
    if (s_ptp_l2_queue == nullptr)
        return false;
    const bool ranked = ptpL2MasterSelectionEnabled;
    s_ptp_l2_master_selection.configure_before_start(ranked, ptpL2ForeignAnnounceTimeoutSeconds * 1000000LL,
                                                     2000000LL << ptpL2LogAnnounceInterval);
    s_ptp_l2_policy_generation.store(webui::service_generation(webui::ptp_l2_service), std::memory_order_release);
    if (xTaskCreatePinnedToCore(ptp_l2_service_task, "ptp_l2_service", PTP_L2_Service_Task_Stack_Size, nullptr, 12, nullptr, 0) != pdPASS)
    {
        vQueueDelete(s_ptp_l2_queue);
        s_ptp_l2_queue = nullptr;
        return false;
    }
    s_ptp_l2_worker_ready.store(true, std::memory_order_release);
    const bool authentication_available = ptpL2AuthenticationEnabled && ptp_l2_auth_available();
    ESP_LOGI(TAG, "L2 PTP GNSS enabled; selection=%s; authentication enabled=%d required=%d available=%d; outgoing=%s",
             ranked ? "ranked election/standby" : "legacy any-Announce suppression",
             static_cast<bool>(ptpL2AuthenticationEnabled), static_cast<bool>(ptpL2AuthenticationRequired), authentication_available,
             authentication_available ? "signed HMAC-SHA256-128 v2.1" : "unsigned v2.0");
    return true;
}
