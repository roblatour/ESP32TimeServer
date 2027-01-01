// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace gnss
{
    inline constexpr size_t ubx_max_payload_size = 512;
    inline constexpr size_t satellite_snapshot_capacity = 32;
    inline constexpr uint8_t unknown_constellation = UINT8_MAX;

    struct SatelliteRecord
    {
        uint8_t constellation = 0;
        uint16_t satellite_id = 0;
        uint8_t cno_dbhz = 0;
        int8_t elevation_deg = INT8_MAX;
        int16_t azimuth_deg = INT16_MAX;
    };

    struct SatelliteSnapshot
    {
        uint32_t generation = 0;
        int64_t received_us = 0;
        uint8_t count = 0;
        bool truncated = false;
        SatelliteRecord satellites[satellite_snapshot_capacity]{};
    };

    class SatelliteSnapshotPublisher
    {
    public:
        bool publish(const SatelliteSnapshot &snapshot)
        {
            const uint8_t current = active_.load();
            const uint8_t target = static_cast<uint8_t>(current ^ 1U);
            // Order the reader's pin/recheck against reuse of the formerly active slot.
            if (readers_[target].load() != 0)
                return false;

            snapshots_[target] = snapshot;
            active_.store(target);
            return true;
        }

        bool read(SatelliteSnapshot &snapshot) const
        {
            for (unsigned attempt = 0; attempt < 2; ++attempt)
            {
                const uint8_t index = active_.load();
                readers_[index].fetch_add(1);
                if (active_.load() != index)
                {
                    readers_[index].fetch_sub(1);
                    continue;
                }

                snapshot = snapshots_[index];
                readers_[index].fetch_sub(1);
                return true;
            }
            return false;
        }

    private:
        SatelliteSnapshot snapshots_[2]{};
        std::atomic<uint8_t> active_{0};
        mutable std::atomic<uint8_t> readers_[2]{};
    };
}
