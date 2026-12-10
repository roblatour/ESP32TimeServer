#pragma once
#include "..\..\main\custom\mqtt_runtime_settings.h"

static mqtt_runtime::Settings s_mqtt_settings = [] {
    mqtt_runtime::Settings settings;
    settings.enabled = mqttEnabled;
    settings.clients = mqttClientReportingEnabled;
    settings.memory = mqttMemoryReportingEnabled;
    settings.historical = mqttHistoricalReportingEnabled;
    settings.distinguish_authenticated = mqttDistinguishAuthenticatedReportingEnabled;
    settings.qos = MQTT_QOS;
    settings.ntp_client_limit = 4096;
    return settings;
}();
