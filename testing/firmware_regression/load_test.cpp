// Exercises the real NTP admission control in main/custom/ntp/ntp_engine.cpp.
#include <cassert>
#include <deque>
#include <initializer_list>
#include "custom/ntp/ntp_engine.h"

static int64_t s_now_us = 0;
int64_t esp_timer_get_time() { return s_now_us; }
static bool s_live_action_active = false;
namespace webui
{
bool live_action_active(int64_t) { return s_live_action_active; }
}

// The admission deadline is private to the engine. Each case starts on a later whole-second epoch, where the previous
// deadline has already passed; whole seconds keep the admission grid identical to a reset deadline.
static int64_t s_epoch_us = 0;
static int64_t start_case()
{
    s_epoch_us = s_epoch_us * 2 + 1000000000;
    s_now_us = s_epoch_us;
    return s_epoch_us;
}
static void test_rate(uint32_t threshold, uint32_t offered, uint32_t expected)
{
    NTP_Requests_Per_Second_Load_Shedding_Threshold = threshold;
    const int64_t epoch = start_case();
    s_ntp_input_count = 0;
    s_first_ntp_input_us = 0;
    s_last_load_shedding_us = 0;
    s_ntp_shed_during_period = false;
    uint32_t admitted = 0;
    std::deque<int64_t> recent_admissions;
    for (uint32_t i = 0; i < offered; ++i)
    {
        s_now_us = epoch + static_cast<int64_t>(i) * 1000000 / offered;
        if (admit_ntp_request())
        {
            ++admitted;
            recent_admissions.push_back(s_now_us);
            while (recent_admissions.front() < s_now_us - 10000)
                recent_admissions.pop_front();
            assert(recent_admissions.size() <= threshold / 100 + NTP_ADMISSION_BURST_REQUESTS);
        }
    }
    assert(admitted == expected + (offered > expected ? NTP_ADMISSION_BURST_REQUESTS - 1 : 0));
    assert(s_ntp_input_count == offered && s_first_ntp_input_us == epoch);
    assert(s_ntp_shed_during_period == (offered > expected));
}

static void test_burst_limit()
{
    NTP_Requests_Per_Second_Load_Shedding_Threshold = 10000;
    s_now_us = start_case() + 99999;
    for (uint32_t i = 0; i < NTP_ADMISSION_BURST_REQUESTS; ++i)
        assert(admit_ntp_request());
    assert(!admit_ntp_request());
    ++s_now_us;
    assert(!admit_ntp_request());
    s_now_us += 98;
    assert(!admit_ntp_request());
    ++s_now_us;
    assert(admit_ntp_request() && !admit_ntp_request());
    s_now_us += 600000000;
    for (uint32_t i = 0; i < NTP_ADMISSION_BURST_REQUESTS; ++i)
        assert(admit_ntp_request());
    assert(!admit_ntp_request());
}

static void test_live_action_reduction()
{
    NTP_Requests_Per_Second_Load_Shedding_Threshold = 10000;
    const int64_t epoch = start_case();
    s_live_action_active = true;
    uint32_t admitted = 0;
    for (uint32_t i = 0; i < 50000; ++i)
    {
        s_now_us = epoch + static_cast<int64_t>(i) * 1000000 / 50000;
        admitted += admit_ntp_request() ? 1 : 0;
    }
    assert(admitted >= 8999 && admitted <= 9000 + NTP_ADMISSION_BURST_REQUESTS - 1);

    // Leaving Live Action restores the full rate immediately without a stall.
    s_live_action_active = false;
    admitted = 0;
    for (uint32_t i = 0; i < 50000; ++i)
    {
        s_now_us = epoch + 1000000 + static_cast<int64_t>(i) * 1000000 / 50000;
        admitted += admit_ntp_request() ? 1 : 0;
    }
    assert(admitted >= 9999 && admitted <= 10000 + NTP_ADMISSION_BURST_REQUESTS);
}

int main()
{
    for (uint32_t threshold : {8500U, 10000U})
    {
        test_rate(threshold, 1000, 1000);
        test_rate(threshold, 11000, threshold);
        test_rate(threshold, 13000, threshold);
        test_rate(threshold, 50000, threshold);
    }
    test_burst_limit();
    test_live_action_reduction();
    start_case();
    s_last_load_shedding_us = 0;
    assert(!ntp_load_shedding_active());
    s_last_load_shedding_us = s_now_us;
    assert(ntp_load_shedding_active());
    s_now_us += 1499999;
    assert(ntp_load_shedding_active());
    ++s_now_us;
    assert(!ntp_load_shedding_active());
    std::puts("PASS: sustained 8,500/10,000 rates at 11k/13k/50k offered load, bounded bursts, 10% Live Action reduction, no window refill and indication expiry");
}
