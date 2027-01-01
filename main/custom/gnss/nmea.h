// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// NMEA sentence parsing (RMC time and GSV satellites).
#pragma once

#include "custom/gnss_receiver.h"

struct nmea_rmc_time_t
{
    int year = 0;
    int month = 0;
    int day = 0;
    int hour = 0;
    int minute = 0;
    int second = 0;
};

[[maybe_unused]] const char *fix_type_to_text(uint8_t fix_type);

extern gnss::SatelliteSnapshotPublisher s_nmea_satellite_snapshots;
bool wait_for_nmea_rmc_time(nmea_rmc_time_t *time_data, uint32_t timeout_ms, bool collect_satellites = true);
