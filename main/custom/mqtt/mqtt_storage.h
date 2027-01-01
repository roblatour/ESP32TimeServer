// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// MQTT report queue storage in RAM and on the TF card.
#pragma once

#include "ESP32TimeServerSettings.h"
#include "custom/mqtt_report_queue.h"

inline constexpr char TF_QUEUE_DIRECTORY[] = "/tfcard/Queue";
using mqtt_ram_queue_t = mqtt_queue::ReportQueue<MQTT_RAM_QUEUE_BYTES>;

extern mqtt_ram_queue_t *s_mqtt_ram_queue;
extern std::atomic<int> s_mqtt_queue_fallback_status;
extern std::atomic<size_t> s_mqtt_queued_messages_count;
extern uint32_t s_mqtt_queued_messages_discarded;
extern std::atomic<bool> s_tf_queue_available;
void *mqtt_allocate_queue_storage(size_t bytes);

bool mqtt_allocate_ram_queue();

void mqtt_fallback_from_tf();

struct mqtt_tf_queue_snapshot_t
{
    size_t count = 0;
    uint64_t next_sequence = 0;
    char oldest_path[128] = "";
};

bool mqtt_tf_queue_files(mqtt_tf_queue_snapshot_t &files);

bool mqtt_enqueue_report(const char *payload);

void mqtt_send_queued_messages();

void setup_mqtt_tf_queue();
