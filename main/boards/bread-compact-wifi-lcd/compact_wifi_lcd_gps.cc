#include "compact_wifi_lcd_gps.h"
#include "compact_wifi_lcd_gps_amap.h"
#include "config.h"
#include "display/lcd_display.h"
#include "display/display.h"

#include <driver/uart.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <lvgl.h>
#include <cstring>

#define TAG "CompactWifiGps"

namespace {

constexpr size_t kGpsRxCap = 600;
constexpr int kUartBuf = 2048;

struct GpsSaveData {
    bool have_update;
    char utc_time[12];
    char latitude[12];
    char ns[3];
    char longitude[13];
    char ew[3];
    bool fix_valid;
};

GpsSaveData s_data{};
char s_rx[kGpsRxCap]{};
size_t s_rx_len;

lv_obj_t* s_cont = nullptr;
lv_obj_t* s_lbl_time = nullptr;
lv_obj_t* s_lbl_lat = nullptr;
lv_obj_t* s_lbl_lon = nullptr;
lv_obj_t* s_lbl_fix = nullptr;

void ClearRx() {
    memset(s_rx, 0, sizeof(s_rx));
    s_rx_len = 0;
}

void EnsureGpsPanel(LcdDisplay* lcd) {
    if (s_cont != nullptr) {
        return;
    }
    DisplayLockGuard lock(lcd);
    lv_obj_t* scr = lv_display_get_screen_active(lv_display_get_default());
    s_cont = lv_obj_create(scr);
    lv_obj_remove_style_all(s_cont);
    lv_obj_set_width(s_cont, LV_HOR_RES);
    lv_obj_set_height(s_cont, LV_SIZE_CONTENT);
    lv_obj_set_style_pad_all(s_cont, 4, 0);
    lv_obj_set_style_pad_row(s_cont, 2, 0);
    lv_obj_set_style_bg_opa(s_cont, LV_OPA_70, 0);
    lv_obj_set_style_bg_color(s_cont, lv_color_hex(0x202020), 0);
    lv_obj_set_style_text_color(s_cont, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_flex_flow(s_cont, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(s_cont, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_align(s_cont, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_scrollbar_mode(s_cont, LV_SCROLLBAR_MODE_OFF);

    s_lbl_fix = lv_label_create(s_cont);
    lv_label_set_text(s_lbl_fix, "GPS: init...");

    s_lbl_time = lv_label_create(s_cont);
    lv_label_set_text(s_lbl_time, "UTC: --");

    s_lbl_lat = lv_label_create(s_cont);
    lv_label_set_text(s_lbl_lat, "Lat: --");

    s_lbl_lon = lv_label_create(s_cont);
    lv_label_set_text(s_lbl_lon, "Lon: --");
}

/** Parse one RMC line (same fields as Arduino gps.cpp: time, A/V, lat, NS, lon, EW). */
void ParseRmcLine(const char* line) {
    char buf[128];
    strncpy(buf, line, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    if (strncmp(buf, "$GPRMC,", 7) != 0 && strncmp(buf, "$GNRMC,", 7) != 0) {
        return;
    }

    char* saveptr = nullptr;
    char* tok = strtok_r(buf, ",", &saveptr);
    int idx = 0;
    memset(&s_data, 0, sizeof(s_data));

    while (tok != nullptr && idx <= 6) {
        switch (idx) {
            case 1:
                strncpy(s_data.utc_time, tok, sizeof(s_data.utc_time) - 1);
                break;
            case 2:
                s_data.fix_valid = (tok[0] == 'A');
                break;
            case 3:
                strncpy(s_data.latitude, tok, sizeof(s_data.latitude) - 1);
                break;
            case 4:
                strncpy(s_data.ns, tok, sizeof(s_data.ns) - 1);
                break;
            case 5:
                strncpy(s_data.longitude, tok, sizeof(s_data.longitude) - 1);
                break;
            case 6: {
                char ew_buf[8]{};
                strncpy(ew_buf, tok, sizeof(ew_buf) - 1);
                char* star = strchr(ew_buf, '*');
                if (star) {
                    *star = '\0';
                }
                strncpy(s_data.ew, ew_buf, sizeof(s_data.ew) - 1);
                break;
            }
            default:
                break;
        }
        tok = strtok_r(nullptr, ",", &saveptr);
        ++idx;
    }

    if (idx < 7) {
        return;
    }

    s_data.have_update = true;

    if (s_data.fix_valid) {
        ESP_LOGI(TAG, "UTC=%s lat=%s %s lon=%s %s", s_data.utc_time, s_data.latitude, s_data.ns, s_data.longitude,
                 s_data.ew);
    }
}

void FeedFromUart() {
    uint8_t tmp[256];
    int n = uart_read_bytes(GPS_UART_NUM, tmp, sizeof(tmp), pdMS_TO_TICKS(50));
    if (n <= 0) {
        return;
    }
    for (int i = 0; i < n; ++i) {
        if (s_rx_len >= kGpsRxCap - 1) {
            ClearRx();
        }
        s_rx[s_rx_len++] = static_cast<char>(tmp[i]);
        s_rx[s_rx_len] = '\0';
    }

    const char* head = strstr(s_rx, "$GPRMC,");
    if (!head) {
        head = strstr(s_rx, "$GNRMC,");
    }
    if (!head) {
        return;
    }
    const char* tail = strstr(head, "\r\n");
    if (!tail || tail <= head) {
        return;
    }

    char line[128];
    size_t line_len = static_cast<size_t>(tail - head);
    if (line_len >= sizeof(line)) {
        line_len = sizeof(line) - 1;
    }
    memcpy(line, head, line_len);
    line[line_len] = '\0';

    ParseRmcLine(line);
    ClearRx();
}

void UpdateLabels(LcdDisplay* lcd) {
    if (!s_data.have_update || s_cont == nullptr) {
        return;
    }
    GpsSaveData snap{};
    memcpy(&snap, &s_data, sizeof(snap));
    s_data.have_update = false;

    if (snap.fix_valid) {
        CompactWifiLcdGpsMaybeAmapFromNmea(snap.latitude, snap.ns[0], snap.longitude, snap.ew[0]);
    }

    DisplayLockGuard lock(lcd);
    if (snap.fix_valid) {
        lv_label_set_text_fmt(s_lbl_fix, "GPS: fix OK");
        lv_label_set_text_fmt(s_lbl_time, "UTC: %s", snap.utc_time);
        lv_label_set_text_fmt(s_lbl_lat, "Lat: %s %s", snap.latitude, snap.ns);
        lv_label_set_text_fmt(s_lbl_lon, "Lon: %s %s", snap.longitude, snap.ew);
    } else {
        lv_label_set_text(s_lbl_fix, "GPS: no fix (open sky)");
        if (snap.utc_time[0] != '\0') {
            lv_label_set_text_fmt(s_lbl_time, "UTC: %s", snap.utc_time);
        } else {
            lv_label_set_text(s_lbl_time, "UTC: --");
        }
        lv_label_set_text(s_lbl_lat, "Lat: --");
        lv_label_set_text(s_lbl_lon, "Lon: --");
    }
}

void InitUart() {
    uart_config_t cfg = {
        .baud_rate = GPS_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(GPS_UART_NUM, kUartBuf, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(GPS_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(GPS_UART_NUM, UART_PIN_NO_CHANGE, GPS_UART_RX_PIN, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "UART%d RX GPIO%d @ %d baud", static_cast<int>(GPS_UART_NUM), static_cast<int>(GPS_UART_RX_PIN),
             GPS_UART_BAUD);
}

void GpsTask(void* arg) {
    auto* lcd = static_cast<LcdDisplay*>(arg);
    InitUart();
    for (;;) {
        if (lcd->IsSetupUICalled()) {
            EnsureGpsPanel(lcd);
        }
        FeedFromUart();
        if (s_cont) {
            UpdateLabels(lcd);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

}  // namespace

void CompactWifiLcdGpsStart(LcdDisplay* display) {
    if (!display) {
        return;
    }
    if (GPS_UART_RX_PIN == GPIO_NUM_NC) {
        ESP_LOGI(TAG, "GPS disabled (GPS_UART_RX_PIN is NC)");
        return;
    }
    xTaskCreate(GpsTask, "gps_rmc", 4096, display, 3, nullptr);
}
