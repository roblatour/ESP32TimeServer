// check_uptime_request is a static function of the status display, which defines its own TAG.
#include "custom/ui/status_display.cpp"

bool check_uptime_request_for_test() { return check_uptime_request(); }

// The generated defaults include only main/custom headers, so the LED driver entry points are defined here.
esp_err_t led_strip_new_rmt_device(const led_strip_config_t *, const led_strip_rmt_config_t *, led_strip_handle_t *)
{
    return ESP_OK;
}
esp_err_t led_strip_set_pixel(led_strip_handle_t, uint32_t, uint32_t, uint32_t, uint32_t) { return ESP_OK; }
esp_err_t led_strip_refresh(led_strip_handle_t) { return ESP_OK; }
esp_err_t ledc_timer_config(const ledc_timer_config_t *) { return ESP_OK; }
esp_err_t ledc_channel_config(const ledc_channel_config_t *) { return ESP_OK; }
esp_err_t ledc_set_duty(ledc_mode_t, ledc_channel_t, uint32_t) { return ESP_OK; }
esp_err_t ledc_update_duty(ledc_mode_t, ledc_channel_t) { return ESP_OK; }
