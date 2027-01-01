// ESP32 Time Server
// Copyright Rob Latour, 2027
// License: MIT
// Website: https://github.com/roblatour/ESP32TimeServer
//

// HTTP response helpers, form decoding and JSON output for the WebUI.
#include "internal.h"

namespace webui::detail
{
    void secure_headers(httpd_req_t *request)
    {
        httpd_resp_set_hdr(request, "Cache-Control", "no-store");
        httpd_resp_set_hdr(request, "X-Content-Type-Options", "nosniff");
        httpd_resp_set_hdr(request, "X-Frame-Options", "DENY");
        httpd_resp_set_hdr(request, "Referrer-Policy", "no-referrer");
        httpd_resp_set_hdr(request, "Content-Security-Policy",
                           "default-src 'none'; script-src 'self'; style-src 'self'; img-src 'self'; "
                           "connect-src 'self'; frame-ancestors 'none'; form-action 'self'; base-uri 'none'");
    }

    esp_err_t json_response(httpd_req_t *request, const char *body)
    {
        secure_headers(request);
        httpd_resp_set_type(request, "application/json");
        return httpd_resp_sendstr(request, body);
    }

    esp_err_t error(httpd_req_t *request, const char *code, const char *message)
    {
        char body[224];
        std::snprintf(body, sizeof(body), "{\"error\":\"%s\"}", message);
        httpd_resp_set_status(request, code);
        return json_response(request, body);
    }

    // Marks an error the WebUI reports in a dialog because it depends on the device's GNSS date and time.
    esp_err_t gnss_time_error(httpd_req_t *request, const char *code, const char *message)
    {
        char body[320];
        std::snprintf(body, sizeof(body), "{\"error\":\"%s\",\"gnssTime\":true}", message);
        httpd_resp_set_status(request, code);
        return json_response(request, body);
    }

    esp_err_t reject_without_draining(httpd_req_t *request, const char *code, const char *message)
    {
        if (request->content_len == 0)
            return error(request, code, message);
        // A successful HTTPD handler would try to drain the unread request body.
        httpd_resp_set_hdr(request, "Connection", "close");
        error(request, code, message);
        return ESP_FAIL;
    }

    namespace
    {
        int hex_digit(char c)
        {
            if (c >= '0' && c <= '9')
                return c - '0';
            if (c >= 'a' && c <= 'f')
                return c - 'a' + 10;
            if (c >= 'A' && c <= 'F')
                return c - 'A' + 10;
            return -1;
        }
    }

    bool decode_form_value(char *text)
    {
        char *out = text;
        while (*text)
        {
            unsigned char c = *text++;
            if (c == '+')
                c = ' ';
            else if (c == '%')
            {
                if (text[0] == '\0' || text[1] == '\0')
                    return false;
                const int hi = hex_digit(text[0]);
                const int lo = hex_digit(text[1]);
                if (hi < 0 || lo < 0)
                    return false;
                c = static_cast<unsigned char>((hi << 4) | lo);
                text += 2;
            }
            if (c < 0x20 || c == 0x7f)
                return false;
            *out++ = c;
        }
        *out = '\0';
        return true;
    }

    namespace
    {
        // Also count four control fields, three key fields, IP mode, MQTT port and retain.
        static_assert(std::size(editable) + timing_fields.size() + network_field_count + secret_field_count +
                              device_text_fields.size() + std::size(service_fields) + 11 <=
                          max_form_fields,
                      "The form must fit every setting and the four control fields in one commit");
    }

    // The request gate serializes both transports and lets them share form storage.
    Form s_form;
}
