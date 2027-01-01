// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// Console, opening messages, mutex creation and open-for-business reporting.
#pragma once

#include <atomic>

extern std::atomic<bool> s_open_for_business_message_written;
void write_opening_messages_to_the_console(bool webui_ready_to_start);

void setup_NVS_storage(bool initialized);

void setup_mutexes_and_semaphores(void);

void write_open_for_business_messages_to_the_console();
