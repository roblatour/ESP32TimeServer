// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// PHC write and frequency servo disciplined from PPS.
#include "custom/ptp/ptp_servo.h"
#include "custom/core/time_base.h"
#include "custom/ntp/ntp_engine.h"
#include "custom/ptp/ptp_clock.h"
#include "custom/ptp/ptp_common.h"
#include "custom/ptp/ptp_latency_calibration.h"
#include "custom/timing/clock_model.h"
#include "custom/timing/pps_capture.h"
#include <cmath>
#include <algorithm>
#include "esp_log.h"
#include "esp_timer.h"

[[maybe_unused]] static const char *TAG = "main_cpp";

// Writes PPS second + time elapsed since the edge (+ the expected write latency) into the EMAC PTP clock.
// The value is read back and rewritten if the write was unusually late (e.g. the task was interrupted).
// The read-back of the first write also measures the write latency (see PTP_LATENCY_AUTO).
// correct_drift: false = elapsed time in oscillator units (PTP_FREE_RUNNING 0, its conversion expects that),
//                true  = elapsed time corrected by the measured ppb, i.e. true time (PTP_FREE_RUNNING 1)
// Returns true if the clock was written.
static bool ptp_write_from_edge(int64_t pps_second, double edge_local_us, bool correct_drift)
{
    static constexpr int64_t acceptDevNs = 2000; // tolerated deviation from the expected write latency
    static constexpr int maxAttempts = 3;

    // Latency in use during this call (the calibration can change it between two calls)
    const int64_t latency_ns = s_ptp_write_latency_ns.load(std::memory_order_relaxed);
    const double ppb = correct_drift ? static_cast<double>(s_clock_ppb.load(std::memory_order_relaxed)) : 0.0;
    bool written = false;

    for (int attempt = 0; attempt < maxAttempts; ++attempt)
    {
        const int64_t ref_ns = local_now_ns();
        const double elapsed_ns = static_cast<double>(ref_ns) - edge_local_us * 1000.0;
        const int64_t total_ns = pps_second * 1000000000LL + llround(elapsed_ns - elapsed_ns * ppb * 1e-9) + latency_ns;

        struct timespec ts{};
        ts.tv_sec = static_cast<time_t>(total_ns / 1000000000LL);
        ts.tv_nsec = static_cast<long>(total_ns % 1000000000LL);
        ptp_invalidate_service();
        if (clock_settime(CLOCK_PTP_SYSTEM, &ts) != 0)
            continue;
        written = true;

        // Read back, bracketed by two local time readings: the middle of the two readings is the time of the PTP read.
        // The PTP clock starts at total_ns when written and runs on from the write instant (ref + actual latency).
        // Therefore rb - (total + (time of the read - ref)) = -actual latency, and the deviation from the expected
        // latency is err + latency_ns.
        struct timespec rb{};
        const int64_t rb_a = local_now_ns();
        if (clock_gettime(CLOCK_PTP_SYSTEM, &rb) != 0)
            break;
        const int64_t rb_b = local_now_ns();
        const int64_t rb_ns = static_cast<int64_t>(rb.tv_sec) * 1000000000LL + rb.tv_nsec;
        const int64_t expected_ns = total_ns + (rb_a + rb_b) / 2 - ref_ns;
        const int64_t err_ns = rb_ns - expected_ns;
        const int64_t dev_ns = err_ns + latency_ns;

#if PTP_LATENCY_AUTO
        // Only the first write of a second is used for the calibration: it is not selected by the retry check below,
        // so the samples are not biased. Readings with a long bracket were interrupted and are dropped.
        if (attempt == 0 && (rb_b - rb_a) <= 3000)
            ptp_latency_calibration_add_sample(-err_ns);
#endif

        if (dev_ns > -acceptDevNs && dev_ns < acceptDevNs)
            break;

        if (debugEnabled)
        {
            ESP_LOGW(TAG, "PTP set retry %d: write deviation %lld ns", attempt + 1, static_cast<long long>(dev_ns));
        }
    }
    return written;
}

static void log_ptp_comp_invalidation(const char *source, double step_ns)
{
    static std::atomic<int64_t> last_log_us{0};
    const int64_t now_us = esp_timer_get_time();
    int64_t previous = last_log_us.load(std::memory_order_relaxed);
    for (;;)
    {
        if (previous != 0 && now_us - previous < 1000000LL)
            return;
        if (last_log_us.compare_exchange_weak(previous, now_us, std::memory_order_relaxed))
            break;
    }
    ESP_LOGW(TAG, "PTP servo %s: step %.1f ns; PTP compensation invalidated", source, step_ns);
}

#if !PTP_FREE_RUNNING
// PTP_FREE_RUNNING 0: sets the EMAC PTP clock to PPS second + time elapsed since the edge (every second) and measures
// the offset of the result against the model clock.
void set_hardware_clock_from_pps(int64_t pps_second, double edge_local_us)
{
    if (!s_ptp_clock_ready.load(std::memory_order_acquire))
        return;

    s_ptp_comp_valid.store(false, std::memory_order_release);
    log_ptp_comp_invalidation("PPS clock update", 0.0);
    if (!ptp_write_from_edge(pps_second, edge_local_us, false))
        return;

    // Offset of the PTP clock against the model clock after this write: mean of several read-backs, each one
    // bracketed by two local time readings (the middle of the bracket is taken as the instant of the read).
    // The model time of that instant is pps_second + (middle - edge); both the PTP clock and the local timebase run on
    // the same oscillator, so no drift term is needed (the conversion applies the ppb to the whole time since the edge).
    // Averaging removes most of the error of the individual write (latency jitter).
    int64_t offset_ns = 0;
#if PTP_OFFSET_MEASUREMENT
    static constexpr int offsetReads = 16;        // about 16 x 3 us
    static constexpr int64_t maxBracketNs = 3000; // longer brackets were interrupted
    static constexpr int minValidReads = 4;
    int64_t offset_sum = 0;
    int valid_reads = 0;
    const int64_t pps_second_ns = pps_second * 1000000000LL;
    for (int i = 0; i < offsetReads; ++i)
    {
        struct timespec rb{};
        const int64_t a = local_now_ns();
        if (clock_gettime(CLOCK_PTP_SYSTEM, &rb) != 0)
            break;
        const int64_t b = local_now_ns();
        if (b - a > maxBracketNs)
            continue;
        const int64_t rb_ns = static_cast<int64_t>(rb.tv_sec) * 1000000000LL + rb.tv_nsec;
        const int64_t model_ns = pps_second_ns + llround(0.5 * static_cast<double>(a + b) - edge_local_us * 1000.0);
        offset_sum += rb_ns - model_ns;
        ++valid_reads;
    }
    if (valid_reads >= minValidReads)
    {
        offset_ns = offset_sum / valid_reads;
        // A deviation of more than 50 us cannot come from the write latency: do not trust the read-backs
        if (offset_ns > 50000 || offset_ns < -50000)
            offset_ns = 0;
    }
    if (debugEnabled)
    {
        s_ptp_offset_dbg_ns.store(static_cast<int32_t>(offset_ns), std::memory_order_relaxed);
        s_ptp_offset_dbg_n.store(valid_reads, std::memory_order_relaxed);
    }
#endif
    ptp_comp_publish(pps_second * 1000000000LL, offset_ns);
    s_ptp_comp_valid.store(true, std::memory_order_release);
}

#else
// ---- Servo of the free-running PTP clock (PTP_FREE_RUNNING 1) ----
// Measurement, once per PPS edge: m = raw PTP time - true time at the edge
//   - with the PTP PPS loopback (PTPPPSLoopbackPin): the EMAC pulse at every PTP second and the GNSS PPS are captured
//     by the same MCPWM timer, m = -(capture of the PTP pulse - capture of the GNSS pulse). 12.5 ns resolution, no
//     software delay in the result. Whole seconds and a plausibility check come from a short software measurement.
//   - otherwise by software: several readings of the PTP clock, each one bracketed by two readings of the fine local
//     timebase; the middle of the bracket is taken as the instant of the reading (median of the shortest brackets).
//     The fixed delay of the reading within the bracket remains as a constant error (some 100 ns). With the loopback
//     this error is measured ("sw-hw" in the debug output) and also removed from software measurements afterwards.
// Filter (alpha-beta): estimates the offset and the free-running rate of the PTP clock (ppb, without the frequency
//   command). The frequency command is known exactly, so it is part of the prediction and not of the estimate.
// Servo: frequency command = -(estimated free-running rate) - offset / PTP_SERVO_TIME_CONSTANT_S, so the PTP clock
//   runs at the GNSS rate and its offset decays slowly. The served time stamps do not depend on the servo: they are
//   converted with the estimated offset (mapping); the servo only keeps the raw PTP clock close to true time.
static constexpr double ptp_filter_alpha = 0.25;          // weight of a new offset measurement

static constexpr double ptp_filter_beta = 0.035;          // weight for the rate (alpha^2 / (2 - alpha))

static constexpr double PTP_SERVO_TIME_CONSTANT_S = 16.0; // decay time of the offset under the servo

static constexpr double ptp_servo_max_slew_ppb = 20000.0; // offset correction at most 20 ppm (20 us per second)

static constexpr int32_t ptp_max_command_ppb = 5000000;   // limit of the frequency command (the HAL clamps at +-5,120,000 ppb)

static constexpr double ptp_step_threshold_ns = 100000.0; // larger offsets are stepped (clock_settime), smaller slewed

static constexpr double ptp_loopback_gate_ns = 20000.0;   // software and loopback measurement must agree within this

// Delay of the loopback path (EMAC pulse -> pad -> capture) minus the delay of the GNSS PPS input path, in ns.
// Both paths go through a pad and the GPIO matrix, so the difference is a few ns at most; 0 is fine.
static constexpr int64_t PTP_PPS_LOOPBACK_DELAY_NS = 0;

static constexpr int ptp_sw_reads_max = 16;

struct ptp_servo_state_t
{
    bool initialized = false;         // the filter has a valid offset estimate for the current epoch
    bool have_rate = false;           // free_ppb is an estimate (kept through holdover and re-initialisations)
    uint32_t epoch = 0;               // epoch of the PTP clock the estimate belongs to
    int64_t last_edge_sec = 0;        // second of the edge of the last estimate
    double offset_ns = 0.0;           // estimated offset at that edge (raw - true)
    double free_ppb = 0.0;            // estimated rate of the PTP clock without frequency command
    int32_t cmd_ppb = 0;              // frequency command in effect (absolute, against the base addend)
    int32_t prev_cmd_ppb = 0;         // command before the last update
    double update_after_edge_s = 0.0; // instant of the last command update, seconds after its edge
    double noise_ns = 0.0;            // running mean of |innovation|
    int rejects = 0;                  // measurements in a row rejected as outliers
    int settle = 0;                   // seconds after a start in which a loopback measurement may replace the estimate
    double sw_bias_ns = 0.0;          // delay error of the software measurement (software - loopback)
    uint32_t sw_bias_samples = 0;
    // statistics for the debug output
    double last_measurement_ns = 0.0;
    double last_innovation_ns = 0.0;
    bool last_from_loopback = false;
    uint32_t loopback_used = 0;
    uint32_t loopback_missing = 0;
    uint32_t loopback_rejected = 0;
    uint32_t outliers = 0;
    uint32_t steps = 0;
    uint32_t steps_suppressed = 0;
    uint32_t command_failures = 0;
};

static ptp_servo_state_t s_ptp_servo; // the PPS task is the only user

// Raw PTP time in ns (directly from the MAC, shorter than clock_gettime)
static bool ptp_read_raw_ns(int64_t &raw_ns)
{
    if (s_ptp_mac != nullptr)
    {
        eth_mac_time_t t{};
        if (esp_eth_mac_get_ptp_time(s_ptp_mac, &t) != ESP_OK)
            return false;
        raw_ns = static_cast<int64_t>(t.seconds) * 1000000000LL + static_cast<int64_t>(t.nanoseconds);
        return true;
    }
    struct timespec ts{};
    if (clock_gettime(CLOCK_PTP_SYSTEM, &ts) != 0)
        return false;
    raw_ns = static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
    return true;
}

// Software measurement of raw PTP - true time at the PPS edge. rate_ppb = current rate of the offset, used to refer
// the readings (some ms after the edge) back to the edge. Returns the number of readings used (0 = failed).
static int ptp_measure_offset_sw(int64_t edge_sec, double edge_local_us, double rate_ppb, int reads,
                                 double &offset_ns, int64_t &bracket_ns)
{
    static int64_t value[ptp_sw_reads_max]; // static: the PPS task has little stack
    static int64_t bracket[ptp_sw_reads_max];
    static constexpr int64_t maxBracketNs = 4000;  // longer brackets were interrupted
    static constexpr int64_t bracketSlackNs = 250; // readings within this of the shortest bracket are used

    const double ppb = static_cast<double>(s_clock_ppb.load(std::memory_order_relaxed));
    const double edge_ns = edge_local_us * 1000.0;
    const int64_t edge_sec_ns = edge_sec * 1000000000LL;
    int n = 0;
    int64_t min_bracket = INT64_MAX;
    reads = std::min(reads, ptp_sw_reads_max);
    for (int i = 0; i < reads; ++i)
    {
        int64_t raw = 0;
        const int64_t a = local_now_ns();
        const bool ok = ptp_read_raw_ns(raw);
        const int64_t b = local_now_ns();
        if (!ok)
            break;
        if (b - a > maxBracketNs)
            continue;
        const double el = static_cast<double>(a + (b - a) / 2) - edge_ns; // local ns since the edge
        const double el_true = el - el * ppb * 1e-9;                      // true ns since the edge
        value[n] = llround(static_cast<double>(raw - edge_sec_ns) - el_true - rate_ppb * el_true * 1e-9);
        bracket[n] = b - a;
        min_bracket = std::min(min_bracket, b - a);
        ++n;
    }
    if (n == 0)
        return 0;

    // Readings with the shortest brackets, median (robust against a reading that caught the second rollover
    // between the seconds and the sub-seconds register)
    int m = 0;
    for (int i = 0; i < n; ++i)
        if (bracket[i] <= min_bracket + bracketSlackNs)
            value[m++] = value[i];
    for (int i = 1; i < m; ++i) // insertion sort
    {
        const int64_t v = value[i];
        int j = i - 1;
        while (j >= 0 && value[j] > v)
        {
            value[j + 1] = value[j];
            --j;
        }
        value[j + 1] = v;
    }
    offset_ns = (m % 2 == 1) ? static_cast<double>(value[m / 2])
                             : 0.5 * (static_cast<double>(value[m / 2 - 1]) + static_cast<double>(value[m / 2]));
    bracket_ns = min_bracket;
    return m;
}

// Phase of the latest PTP loopback pulse against the GNSS PPS capture, in capture ticks (> 0: the PTP pulse came
// later). Waits up to 300 us for a PTP pulse that follows the GNSS pulse closely.
static bool ptp_loopback_phase_ticks(uint32_t gnss_cap_ticks, int32_t &phase_ticks)
{
    const int32_t half_second = static_cast<int32_t>(s_pps_capture_hz / 2);
    bool waited = false;
    for (int pass = 0; pass < 4; ++pass)
    {
        const uint32_t head = s_ptp_pps_capture_head.load(std::memory_order_acquire);
        bool found = false;
        int32_t best = 0;
        for (uint32_t k = 0; k < ptp_pps_capture_ring_size && k < head; ++k)
        {
            const uint32_t c = s_ptp_pps_captures[(head - 1 - k) % ptp_pps_capture_ring_size].load(std::memory_order_relaxed);
            const int32_t d = static_cast<int32_t>(c - gnss_cap_ticks); // modulo arithmetic handles the 32 bit wrap
            if (d > -half_second && d < half_second && (!found || std::llabs(d) < std::llabs(best)))
            {
                best = d;
                found = true;
            }
        }
        if (s_ptp_pps_capture_head.load(std::memory_order_acquire) != head)
            continue; // a capture arrived while reading: read again
        if (found)
        {
            phase_ticks = best;
            return true;
        }
        if (waited)
            return false;
        waited = true;
        const int64_t until_ns = local_now_ns() + 300000;
        while (local_now_ns() < until_ns && s_ptp_pps_capture_head.load(std::memory_order_acquire) == head)
        {
        }
    }
    return false;
}

// Applies a frequency command (ppb, absolute against the base addend). Returns false if the EMAC refused it.
static bool ptp_apply_command(int32_t cmd_ppb)
{
    ptp_servo_state_t &st = s_ptp_servo;
    if (cmd_ppb == st.cmd_ppb)
        return true;
    if (s_ptp_mac == nullptr || esp_eth_mac_adj_ptp_time(s_ptp_mac, cmd_ppb) != ESP_OK)
    {
        ++st.command_failures;
        return false;
    }
    st.cmd_ppb = cmd_ppb;
    return true;
}

// Sets the PTP clock to true time (for large offsets only); the filter starts again in the new epoch
static void ptp_servo_step(int64_t edge_sec, double edge_local_us, double offset_ns)
{
    ptp_servo_state_t &st = s_ptp_servo;
    s_ptp_comp_valid.store(false, std::memory_order_release);
    log_ptp_comp_invalidation("clock step", offset_ns);
    ptp_invalidate_service();
    // Run at the estimated GNSS rate right away, so the raw clock is usable until the next measurement
    ptp_apply_command(static_cast<int32_t>(std::clamp(llround(-st.free_ppb), static_cast<long long>(-ptp_max_command_ppb),
                                                      static_cast<long long>(ptp_max_command_ppb))));
    const bool written = ptp_write_from_edge(edge_sec, edge_local_us, true);
    st.epoch = s_ptp_epoch.fetch_add(1, std::memory_order_acq_rel) + 1;
    st.initialized = false;
    ++st.steps;
    if (debugEnabled)
    {
        ESP_LOGI(TAG, "PTP clock %s (offset was %.1f us)", written ? "set" : "could not be set", offset_ns / 1000.0);
    }
    else
    {
        (void)offset_ns;
        (void)written;
    }
}

static bool ptp_servo_step_allowed(double offset_ns)
{
    if (gnss_timing_currently_valid())
        return true;
    ++s_ptp_servo.steps_suppressed;
    if (debugEnabled)
    {
        static int64_t s_last_log_us = -1000000;
        const int64_t now_us = esp_timer_get_time();
        if (now_us - s_last_log_us >= 1000000)
        {
            ESP_LOGW(TAG, "PTP servo step suppressed without GNSS: offset %.1f ns", offset_ns);
            s_last_log_us = now_us;
        }
    }
    else
    {
        (void)offset_ns;
    }
    return false;
}

// Called by the PPS task for every accepted PPS edge (s_time_mutex held, after the model clock was published).
// rate_valid: the PPS task has a frequency estimate of the crystal (s_clock_ppb), used as the start value of the rate.
void ptp_servo_update(int64_t edge_sec, double edge_local_us, uint32_t gnss_cap_ticks, bool rate_valid)
{
    ptp_servo_state_t &st = s_ptp_servo;
    if (!s_ptp_clock_ready.load(std::memory_order_acquire) || !rate_valid)
        return;

    const uint32_t epoch = s_ptp_epoch.load(std::memory_order_acquire);
    if (s_ptp_addend_reset.exchange(false, std::memory_order_acq_rel))
    {
        // The PTP block was initialised again (Ethernet recovery): the hardware runs without frequency command
        st.cmd_ppb = 0;
        st.prev_cmd_ppb = 0;
    }
    if (epoch != st.epoch)
    {
        st.epoch = epoch;
        st.initialized = false;
    }
    if (!st.have_rate)
    {
        // The PTP clock runs on the same crystal as the local timebase: start with the measured oscillator error
        st.free_ppb = static_cast<double>(s_clock_ppb.load(std::memory_order_relaxed));
        st.have_rate = true;
    }

    // ---- Measurement ----
    // The first measurement after a (re)start comes from the software readings only: a loopback pulse captured
    // before the clock was set belongs to the old clock
    const bool loopback = s_ptp_loopback_active.load(std::memory_order_acquire) && st.initialized;
    double sw_offset_ns = 0.0;
    int64_t sw_bracket_ns = 0;
    const int sw_reads = ptp_measure_offset_sw(edge_sec, edge_local_us, st.free_ppb + st.cmd_ppb, loopback ? 4 : ptp_sw_reads_max,
                                               sw_offset_ns, sw_bracket_ns);
    if (s_ptp_epoch.load(std::memory_order_acquire) != epoch || !s_ptp_clock_ready.load(std::memory_order_acquire))
        return; // the clock was set or re-initialised meanwhile
    if (sw_reads == 0)
        return; // keep extrapolating with the last mapping

    const double sw_corrected_ns = sw_offset_ns - st.sw_bias_ns; // sw_bias_ns stays 0 without loopback
    double measurement_ns = sw_corrected_ns;
    bool from_loopback = false;
    if (loopback)
    {
        int32_t phase_ticks = 0;
        if (ptp_loopback_phase_ticks(gnss_cap_ticks, phase_ticks))
        {
            // The PTP pulse marks a whole PTP second. It came phase after the GNSS pulse, so at the GNSS edge the PTP
            // clock was phase short of a whole second; the whole seconds come from the software measurement.
            double hw_ns = -static_cast<double>(phase_ticks) * 1e9 / static_cast<double>(s_pps_capture_hz) +
                           static_cast<double>(PTP_PPS_LOOPBACK_DELAY_NS);
            hw_ns += std::round((sw_offset_ns - hw_ns) / 1e9) * 1e9;
            if (fabs(hw_ns - sw_corrected_ns) <= ptp_loopback_gate_ns)
            {
                measurement_ns = hw_ns;
                from_loopback = true;
                ++st.loopback_used;
            }
            else
                ++st.loopback_rejected;
        }
        else
            ++st.loopback_missing;

        static bool warned = false;
        if (!warned && st.loopback_used == 0 && st.loopback_missing + st.loopback_rejected >= 30)
        {
            warned = true;
            TIMING_LOGW(TAG, "PTP PPS loopback on GPIO %d: no usable pulses (%lu missing, %lu implausible); is the pin free and unconnected?",
                        PTPPPSLoopbackPin, static_cast<unsigned long>(st.loopback_missing), static_cast<unsigned long>(st.loopback_rejected));
        }
    }
    st.last_measurement_ns = measurement_ns;
    st.last_from_loopback = from_loopback;

    // ---- Filter ----
    const int64_t dt = edge_sec - st.last_edge_sec;
    if (!st.initialized || dt <= 0 || dt > 60)
    {
        if (fabs(measurement_ns) > ptp_step_threshold_ns)
        {
            if (ptp_servo_step_allowed(measurement_ns))
                ptp_servo_step(edge_sec, edge_local_us, measurement_ns);
            return;
        }
        st.offset_ns = measurement_ns;
        st.noise_ns = 0.0;
        st.rejects = 0;
        st.last_innovation_ns = 0.0;
        st.settle = 3;
        st.initialized = true;
    }
    else
    {
        // Prediction: the old command until the last update, the current command after it
        const double pred_ns = st.offset_ns + (st.free_ppb + st.prev_cmd_ppb) * st.update_after_edge_s +
                               (st.free_ppb + st.cmd_ppb) * (static_cast<double>(dt) - st.update_after_edge_s);
        const double innovation_ns = measurement_ns - pred_ns;
        st.last_innovation_ns = innovation_ns;
        const double gate_ns = std::max(from_loopback ? 1000.0 : 3000.0, 8.0 * st.noise_ns);
        // Shortly after a start the first loopback measurement replaces the software start value (whose delay
        // error is not known yet)
        const bool restart_from_loopback = st.settle > 0 && from_loopback && fabs(innovation_ns) > gate_ns;
        double offset_ns = st.offset_ns;
        double free_ppb = st.free_ppb;
        double noise_ns = st.noise_ns;

        if (restart_from_loopback)
        {
            offset_ns = measurement_ns;
            noise_ns = 0.0;
        }
        else if (fabs(innovation_ns) > gate_ns && st.rejects < 4)
        {
            // Outlier: coast on the prediction (the published mapping stays valid, the command is unchanged)
            ++st.rejects;
            ++st.outliers;
            if (st.settle > 0)
                --st.settle;
            st.offset_ns = pred_ns;
            st.last_edge_sec = edge_sec;
            st.prev_cmd_ppb = st.cmd_ppb;
            st.update_after_edge_s = 0.0;
            return;
        }
        else if (fabs(innovation_ns) > gate_ns)
        {
            // Five in a row: the clock really moved, take the measurement as the new start (and the rate
            // estimate of the PPS task, in case the rate estimate was the problem)
            if (debugEnabled)
            {
                ESP_LOGW(TAG, "PTP servo: offset jumped by %.1f us, filter restarted", innovation_ns / 1000.0);
            }
            offset_ns = measurement_ns;
            free_ppb = static_cast<double>(s_clock_ppb.load(std::memory_order_relaxed));
            noise_ns = 0.0;
        }
        else
        {
            offset_ns = pred_ns + ptp_filter_alpha * innovation_ns;
            free_ppb += ptp_filter_beta * innovation_ns / static_cast<double>(dt);
            noise_ns += (fabs(innovation_ns) - noise_ns) / 16.0;
        }
        if (fabs(offset_ns) > ptp_step_threshold_ns && !ptp_servo_step_allowed(offset_ns))
            return;
        st.offset_ns = offset_ns;
        st.free_ppb = free_ppb;
        st.noise_ns = noise_ns;
        st.settle = restart_from_loopback ? 0 : std::max(0, st.settle - 1);
        st.rejects = 0;

        if (fabs(st.offset_ns) > ptp_step_threshold_ns)
        {
            ptp_servo_step(edge_sec, edge_local_us, st.offset_ns);
            return;
        }

        // Delay error of the software measurement, learned while the loopback works (running mean, weight 1/64)
        if (from_loopback && st.noise_ns < 200.0)
        {
            const double sample = sw_offset_ns - measurement_ns;
            st.sw_bias_ns = (st.sw_bias_samples < 64)
                                ? (st.sw_bias_ns * st.sw_bias_samples + sample) / (st.sw_bias_samples + 1)
                                : st.sw_bias_ns + (sample - st.sw_bias_ns) / 64.0;
            if (st.sw_bias_samples < UINT32_MAX)
                ++st.sw_bias_samples;
        }
    }
    st.last_edge_sec = edge_sec;

    // ---- Servo ----
    const double correction_ppb = std::clamp(-st.offset_ns / PTP_SERVO_TIME_CONSTANT_S, -ptp_servo_max_slew_ppb, ptp_servo_max_slew_ppb);
    const int32_t command = static_cast<int32_t>(std::clamp(llround(-st.free_ppb + correction_ppb),
                                                            static_cast<long long>(-ptp_max_command_ppb),
                                                            static_cast<long long>(ptp_max_command_ppb)));
    const int32_t old_command = st.cmd_ppb;
    ptp_apply_command(command);
    const double update_local_s = std::max(0.0, (static_cast<double>(local_now_ns()) - edge_local_us * 1000.0) * 1e-9);
    const double update_s = update_local_s - update_local_s * static_cast<double>(s_clock_ppb.load(std::memory_order_relaxed)) * 1e-9;
    st.prev_cmd_ppb = old_command;
    st.update_after_edge_s = update_s;

    // ---- Mapping, reference point = instant of this update ----
    const double ref_offset_ns = st.offset_ns + (st.free_ppb + old_command) * update_s;
    const int64_t ref_true_ns = edge_sec * 1000000000LL + llround(update_s * 1e9);
    ptp_map_publish(ref_true_ns + llround(ref_offset_ns), llround(ref_offset_ns),
                    llround((st.free_ppb + old_command) * 1000.0), llround((st.free_ppb + st.cmd_ppb) * 1000.0));
    s_ptp_comp_valid.store(true, std::memory_order_release);
}

// Called by the PPS task when the PPS is lost: stop the offset correction and keep the PTP clock on the estimated
// rate (holdover). The mapping continues from the current offset.
void ptp_servo_holdover()
{
    ptp_servo_state_t &st = s_ptp_servo;
    if (!st.initialized || !s_ptp_clock_ready.load(std::memory_order_acquire) || !s_ptp_comp_valid.load(std::memory_order_acquire))
        return;
    int64_t raw_ns = 0;
    int64_t offset_ns = 0;
    if (!ptp_read_raw_ns(raw_ns) || !ptp_map_offset_at(raw_ns, offset_ns))
        return;
    const int32_t old_command = st.cmd_ppb;
    ptp_apply_command(static_cast<int32_t>(std::clamp(llround(-st.free_ppb), static_cast<long long>(-ptp_max_command_ppb),
                                                      static_cast<long long>(ptp_max_command_ppb))));
    ptp_map_publish(raw_ns, offset_ns, llround((st.free_ppb + old_command) * 1000.0), llround((st.free_ppb + st.cmd_ppb) * 1000.0));
    st.initialized = false; // the next PPS edge starts the filter again, the rate estimate is kept
    if (debugEnabled)
    {
        ESP_LOGI(TAG, "PTP servo: holdover, offset %.1f ns, rate %.3f ppb, command %d ppb", static_cast<double>(offset_ns),
                 st.free_ppb, static_cast<int>(st.cmd_ppb));
    }
}

// Status line of the servo (debug output of the PPS task)
[[maybe_unused]] void ptp_servo_log_status()
{
    const ptp_servo_state_t &st = s_ptp_servo;
    ESP_LOGI(TAG, "PTP: %s offset %.1f ns (meas %.1f, innov %.1f, noise %.1f) rate %.3f ppb cmd %d ppb | outliers %lu steps %lu cmd err %lu",
             st.last_from_loopback ? "loopback" : "software", st.offset_ns, st.last_measurement_ns, st.last_innovation_ns,
             st.noise_ns, st.free_ppb, static_cast<int>(st.cmd_ppb), static_cast<unsigned long>(st.outliers),
             static_cast<unsigned long>(st.steps), static_cast<unsigned long>(st.command_failures));
    if (s_ptp_loopback_active.load(std::memory_order_relaxed))
        ESP_LOGI(TAG, "PTP loopback: used %lu missing %lu rejected %lu | software - loopback %.1f ns (%lu)",
                 static_cast<unsigned long>(st.loopback_used), static_cast<unsigned long>(st.loopback_missing),
                 static_cast<unsigned long>(st.loopback_rejected), st.sw_bias_ns, static_cast<unsigned long>(st.sw_bias_samples));
}

#endif
