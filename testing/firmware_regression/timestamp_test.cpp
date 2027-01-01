#include <algorithm>
#include <atomic>
#include <cassert>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include "custom/ntp/ntp_engine.cpp"

extern "C" int64_t esp_timer_get_time(void) { return 1000000; }

static unsigned s_logs = 0, s_hw_transmits = 0, s_plain_transmits = 0;
void esp_log_write(esp_log_level_t, const char *, const char *, ...) { ++s_logs; }

static eth_mac_time_t s_timestamp{1700000000U, 500000000U};
static int s_read_error = 0;
static int64_t s_timestamp_age_ns = 10000;
static esp_err_t s_transmit_result = ESP_OK;
int clock_gettime(clockid_t clock, timespec *now)
{
    assert(clock == CLOCK_PTP_SYSTEM);
    const int64_t ns = static_cast<int64_t>(s_timestamp.seconds) * 1000000000LL +
                       s_timestamp.nanoseconds + s_timestamp_age_ns;
    now->tv_sec = static_cast<time_t>(ns / 1000000000LL);
    now->tv_nsec = static_cast<long>(ns % 1000000000LL);
    return s_read_error;
}
esp_err_t esp_eth_transmit_ctrl_vargs(esp_eth_handle_t, void *ctrl, uint32_t argc, ...)
{
    assert(argc == 2);
    ++s_hw_transmits;
    *static_cast<eth_mac_time_t *>(ctrl) = s_timestamp;
    return s_transmit_result;
}
esp_err_t esp_eth_transmit(esp_eth_handle_t, void *, size_t)
{
    ++s_plain_transmits;
    return ESP_OK;
}

#if PTP_FREE_RUNNING
static void publish_ptp_mapping(int64_t anchor_ns, int64_t offset_ns)
{
    ptp_map_publish(anchor_ns, offset_ns, 0, 0);
}
static void set_ptp_mapping_sequence(uint32_t sequence) { s_ptpmap_seq = sequence; }
#else
static void publish_ptp_mapping(int64_t anchor_ns, int64_t offset_ns) { ptp_comp_publish(anchor_ns, offset_ns); }
static void set_ptp_mapping_sequence(uint32_t sequence) { s_ptp_comp_seq = sequence; }
#endif

int main()
{
    s_timescale_requalification_required = false;
    s_ptp_clock_ready = true;
    s_ptp_comp_valid = true;
    s_leap_state.publish({true, 37, 0, 0, esp_timer_get_time()});
    int64_t offset = 0;
#if PTP_FREE_RUNNING
    publish_ptp_mapping(1700000000500000000LL, 1000);
    assert(ptp_map_offset_at(1700000000500000000LL, offset) && offset == 1000);
#else
    publish_ptp_mapping(1700000000000000000LL, 1000);
    int64_t anchor = 0;
    assert(ptp_comp_read(anchor, offset) && offset == 1000);
#endif
    const uint64_t expected = ntp64_from_unix_ns(1699999963499999000LL);
    assert(ntp64_from_hardware_timestamp(s_timestamp) == expected);
    uint8_t ptp[10]{};
    assert(ptp_write_timestamp(ptp, s_timestamp));
    uint64_t ptp_seconds = 0;
    uint32_t ptp_nanoseconds = 0;
    for (unsigned i = 0; i < 6; ++i)
        ptp_seconds = (ptp_seconds << 8) | ptp[i];
    for (unsigned i = 6; i < 10; ++i)
        ptp_nanoseconds = (ptp_nanoseconds << 8) | ptp[i];
    assert(ptp_seconds == 1700000000ULL && ptp_nanoseconds == 499999000U);
    s_ptp_comp_valid = false;
    assert(ntp64_from_hardware_timestamp(s_timestamp) == 0);
    assert(!ptp_write_timestamp(ptp, s_timestamp));
    s_ptp_comp_valid = true;
    set_ptp_mapping_sequence(1);
    assert(ntp64_from_hardware_timestamp(s_timestamp) == 0);
    assert(!ptp_write_timestamp(ptp, s_timestamp));
    set_ptp_mapping_sequence(2);
    assert(!timestamp_is_valid(nullptr));
    const eth_mac_time_t empty{};
    assert(!timestamp_is_valid(&empty));
    const eth_mac_time_t invalid{1700000000U, 1000000000U};
    assert(!timestamp_is_valid(&invalid));
    assert(ntp64_from_hardware_timestamp(invalid) == 0);
    assert(!ptp_write_timestamp(ptp, invalid));

    uint8_t frame[48]{};
    uint64_t tx = 0;
    assert(transmit_with_hw_timestamp(nullptr, frame, sizeof(frame), &tx) == ESP_OK && tx == expected);
    const eth_mac_time_t valid = s_timestamp;
    s_timestamp = {};
    for (int i = 0; i < 5; ++i)
    {
        tx = 123;
        assert(transmit_with_hw_timestamp(nullptr, frame, sizeof(frame), &tx) == ESP_OK && tx == 0);
    }
    assert(s_hw_tx_timestamp_failures == 5 && s_hw_tx_timestamp_recovery_requested);
    s_timestamp = valid;
    assert(transmit_with_hw_timestamp(nullptr, frame, sizeof(frame), &tx) == ESP_OK && tx == expected);
    assert(s_hw_tx_timestamp_failures == 0 && !s_hw_tx_timestamp_recovery_requested);

    s_timestamp_age_ns = 100000000;
    assert(transmit_with_hw_timestamp(nullptr, frame, sizeof(frame), &tx) == ESP_OK && tx == 0);
    assert(s_hw_tx_timestamp_failures == 1);
    s_timestamp_age_ns = -2000000;
    assert(transmit_with_hw_timestamp(nullptr, frame, sizeof(frame), &tx) == ESP_OK && tx == 0);
    s_timestamp_age_ns = 10000;
    s_read_error = -1;
    assert(transmit_with_hw_timestamp(nullptr, frame, sizeof(frame), &tx) == ESP_OK && tx == 0);
    s_read_error = 0;
    s_transmit_result = ESP_ERR_NO_MEM;
    const uint32_t failures = s_hw_tx_timestamp_failures;
    assert(transmit_with_hw_timestamp(nullptr, frame, sizeof(frame), &tx) == ESP_ERR_NO_MEM);
    assert(s_hw_tx_timestamp_failures == failures);
    s_transmit_result = ESP_ERR_TIMEOUT;
    for (int i = 0; i < 5; ++i)
        assert(transmit_with_hw_timestamp(nullptr, frame, sizeof(frame), &tx) == ESP_ERR_TIMEOUT);
    assert(s_hw_tx_timestamp_recovery_requested);
    s_transmit_result = ESP_OK;
    assert(transmit_with_hw_timestamp(nullptr, frame, sizeof(frame), &tx) == ESP_OK && tx == expected);
    assert(!s_hw_tx_timestamp_recovery_requested);
    s_ptp_comp_valid = false;
    assert(transmit_with_hw_timestamp(nullptr, frame, sizeof(frame), &tx) == ESP_OK && tx == 0);
    s_ptp_comp_valid = true;
    s_ptp_clock_ready = false;
    const unsigned calls = s_hw_transmits;
    assert(transmit_with_hw_timestamp(nullptr, frame, sizeof(frame), &tx) == ESP_ERR_INVALID_STATE);
    assert(s_hw_transmits == calls);
    assert(s_plain_transmits == 0);
    assert(s_logs == (debugEnabled ? 2U : 0U));
    for (const int8_t change : {int8_t{1}, int8_t{-1}})
    {
        const timescale::LeapSeconds leap{true, 37, change, 1893456000, esp_timer_get_time()};
        s_leap_state.publish(leap);
        const int64_t boundary_ns = leap.event_tai() * 1000000000LL;
        publish_ptp_mapping(boundary_ns - 3000000000LL, 0);
        for (const int64_t delta : {-2000000000LL, -1000000000LL, -1LL, 0LL, 1LL, 1000000000LL})
        {
            const int64_t tai_ns = boundary_ns + delta;
            const eth_mac_time_t stamp{static_cast<uint32_t>(tai_ns / 1000000000LL),
                                       static_cast<uint32_t>(tai_ns % 1000000000LL)};
            assert(ntp64_from_hardware_timestamp(stamp) == ntp64_from_unix_ns(leap.to_utc_ns(tai_ns)));
            assert(ptp_write_timestamp(ptp, stamp));
            uint64_t seconds = 0;
            uint32_t nanos = 0;
            for (unsigned i = 0; i < 6; ++i)
                seconds = (seconds << 8) | ptp[i];
            for (unsigned i = 6; i < 10; ++i)
                nanos = (nanos << 8) | ptp[i];
            assert(seconds == stamp.seconds && nanos == stamp.nanoseconds);
        }
    }
    s_leap_state.publish({});
    assert(ntp64_from_hardware_timestamp(s_timestamp) == 0);
    assert(!ptp_write_timestamp(ptp, s_timestamp));
    std::puts("PASS: hardware timestamps, missing/stale timestamps, recovery signaling, no software downgrade");
}
