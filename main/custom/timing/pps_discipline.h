// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// PPS edge filtering and system clock discipline task.
#pragma once



void pps_discipline_task(void *parameter);
