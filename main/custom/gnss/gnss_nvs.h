// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Persisted GNSS receiver identity and baud rate data.
#pragma once

#include <atomic>
#include <vector>

struct gnss_identity_t
{
    bool valid = false;
    char type[16] = "";
    char value[96] = "";
};

struct gnss_nvs_data_t
{
    bool has_stored_data = false;
    bool has_id_type = false;
    char id_type[16] = "";
    char id_value[96] = "";
    uint32_t initial_baud = 0;
    uint32_t max_baud = 0;
};

uint32_t get_highest_candidate_gnss_baud();

void build_candidate_baud_rates(std::vector<uint32_t> &out);

bool load_gnss_nvs_data(gnss_nvs_data_t *data);

bool save_gnss_nvs_data(const gnss_identity_t &identity, uint32_t initial_baud, uint32_t max_baud);

bool save_gnss_nvs_initial_baud(uint32_t initial_baud);

void clear_gnss_nvs_data();

gnss_identity_t query_gnss_identity();

bool gnss_identity_matches(const gnss_nvs_data_t &stored, const gnss_identity_t &current);
