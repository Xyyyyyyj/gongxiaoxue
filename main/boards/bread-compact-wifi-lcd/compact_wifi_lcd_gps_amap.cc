#include "compact_wifi_lcd_gps_amap.h"
#include "config.h"
#include "board.h"
#include <http.h>
#include "application.h"
#include "device_state.h"
#include "assets/lang_config.h"

#include <cJSON.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#define TAG "CompactWifiGpsAmap"

/** 与高德 regeo + extensions=all 返回的 roads[] 单条字段一致：id/location/direction/name/distance */
struct AmapRoadEntry {
    char id[48];
    char location[48];
    char direction[16];
    char name[96];
    char distance[24];
};

static void JsonScalarToBuf(cJSON* j, char* buf, size_t buflen) {
    if (!buf || buflen == 0) {
        return;
    }
    buf[0] = '\0';
    if (j == nullptr) {
        return;
    }
    if (cJSON_IsString(j) && j->valuestring) {
        snprintf(buf, buflen, "%s", j->valuestring);
    } else if (cJSON_IsNumber(j)) {
        snprintf(buf, buflen, "%.6g", j->valuedouble);
    }
}

/** 从 roads 数组中取第一条可播报记录（name 为非空字符串），字段与官方 JSON 对齐 */
static bool ParseFirstRoadFromRegeocode(cJSON* regeocode, AmapRoadEntry* out) {
    if (!cJSON_IsObject(regeocode) || out == nullptr) {
        return false;
    }
    cJSON* roads = cJSON_GetObjectItem(regeocode, "roads");
    if (!cJSON_IsArray(roads)) {
        return false;
    }
    const int n = cJSON_GetArraySize(roads);
    for (int i = 0; i < n; ++i) {
        cJSON* road = cJSON_GetArrayItem(roads, i);
        if (!cJSON_IsObject(road)) {
            continue;
        }
        cJSON* jname = cJSON_GetObjectItem(road, "name");
        if (!cJSON_IsString(jname) || jname->valuestring == nullptr || jname->valuestring[0] == '\0') {
            continue;
        }
        memset(out, 0, sizeof(*out));
        snprintf(out->name, sizeof(out->name), "%s", jname->valuestring);
        JsonScalarToBuf(cJSON_GetObjectItem(road, "id"), out->id, sizeof(out->id));
        JsonScalarToBuf(cJSON_GetObjectItem(road, "location"), out->location, sizeof(out->location));
        JsonScalarToBuf(cJSON_GetObjectItem(road, "direction"), out->direction, sizeof(out->direction));
        JsonScalarToBuf(cJSON_GetObjectItem(road, "distance"), out->distance, sizeof(out->distance));
        return true;
    }
    return false;
}

static bool NmeaLatToDecimal(const char* nmea, char ns, double* out_deg) {
    if (!nmea || !nmea[0] || !out_deg) {
        return false;
    }
    int d = (nmea[0] - '0') * 10 + (nmea[1] - '0');
    if (d < 0 || d > 90) {
        return false;
    }
    double minutes = strtod(nmea + 2, nullptr);
    double dec = d + minutes / 60.0;
    if (ns == 'S' || ns == 's') {
        dec = -dec;
    }
    *out_deg = dec;
    return true;
}

static bool NmeaLonToDecimal(const char* nmea, char ew, double* out_deg) {
    if (!nmea || !nmea[0] || !out_deg) {
        return false;
    }
    char degbuf[4] = {nmea[0], nmea[1], nmea[2], '\0'};
    int d = atoi(degbuf);
    if (d < 0 || d > 180) {
        return false;
    }
    double minutes = strtod(nmea + 3, nullptr);
    double dec = d + minutes / 60.0;
    if (ew == 'W' || ew == 'w') {
        dec = -dec;
    }
    *out_deg = dec;
    return true;
}

static int64_t s_last_regeo_us = 0;
static double s_last_regeo_lat = 0;
static double s_last_regeo_lon = 0;

/** 逆地理 + 导航播报仅做一次（上电后首次成功），避免每 120s / 位移阈值重复打日志与弹 Alert */
static std::atomic<bool> s_amap_regeo_announced{false};

static bool ShouldQueryAmap(double lat_deg, double lon_deg) {
    if (AMAP_WEB_API_KEY[0] == '\0') {
        return false;
    }
    DeviceState st = Application::GetInstance().GetDeviceState();
    if (st != kDeviceStateIdle && st != kDeviceStateListening) {
        return false;
    }
    int64_t now = esp_timer_get_time();
    constexpr int64_t kMinIntervalUs = 120LL * 1000000;
    constexpr double kMoveMeters = 200.0;
    if (s_last_regeo_us != 0 && (now - s_last_regeo_us) < kMinIntervalUs) {
        double dlat = (lat_deg - s_last_regeo_lat) * 111000.0;
        double dlon = (lon_deg - s_last_regeo_lon) * 111000.0 * std::cos(lat_deg * 0.017453292519943295);
        if ((dlat * dlat + dlon * dlon) < (kMoveMeters * kMoveMeters)) {
            return false;
        }
    }
    s_last_regeo_us = now;
    s_last_regeo_lat = lat_deg;
    s_last_regeo_lon = lon_deg;
    return true;
}

struct RegeoTaskParam {
    double lat_deg;
    double lon_deg;
};

/**
 * esp-ml307 HttpClient：接收侧 body_chunks 总缓冲约 8KB，ReadAll() 在 eof 前不会从队列取数据，
 * 响应体一大（高德 extensions=all 很容易几十 KB）TCP 回调会卡在 write_cv_，eof 永远不到 → 无后续日志。
 * 用 Read() 边收边排空队列即可正常结束。
 */
static std::string ReadHttpResponseBodyStreaming(Http* http, size_t max_bytes = 384 * 1024) {
    std::string body;
    body.reserve(8192);
    char buf[1024];
    for (;;) {
        const int n = http->Read(buf, sizeof(buf));
        if (n < 0) {
            ESP_LOGW(TAG, "regeo: HTTP Read 返回错误");
            break;
        }
        if (n == 0) {
            break;
        }
        body.append(buf, static_cast<size_t>(n));
        if (body.size() > max_bytes) {
            ESP_LOGW(TAG, "regeo: 响应体超过 %u 字节，已停止读取", static_cast<unsigned>(max_bytes));
            break;
        }
    }
    return body;
}

static void AmapRegeoTask(void* arg) {
    auto* p = static_cast<RegeoTaskParam*>(arg);
    const double lat = p->lat_deg;
    const double lon = p->lon_deg;
    delete p;

    char url[512];
    int n = snprintf(url, sizeof(url),
                     "https://restapi.amap.com/v3/geocode/regeo?key=%s&location=%.7f,%.7f&extensions=all",
                     AMAP_WEB_API_KEY, lon, lat);
    if (n <= 0 || n >= static_cast<int>(sizeof(url))) {
        ESP_LOGW(TAG, "regeo URL truncated");
        vTaskDelete(nullptr);
        return;
    }
    ESP_LOGI(TAG, "regeo 请求 location=lon,lat -> %.7f,%.7f (十进制度)", lon, lat);

    auto* net = Board::GetInstance().GetNetwork();
    if (net == nullptr) {
        ESP_LOGW(TAG, "regeo: no network");
        vTaskDelete(nullptr);
        return;
    }

    auto http = net->CreateHttp(0);
    http->SetTimeout(20000);
    if (!http->Open("GET", url)) {
        ESP_LOGW(TAG, "regeo: HTTP open failed");
        http->Close();
        vTaskDelete(nullptr);
        return;
    }
    const int code = http->GetStatusCode();
    if (code != 200) {
        ESP_LOGW(TAG, "regeo: HTTP %d", code);
        http->Close();
        vTaskDelete(nullptr);
        return;
    }
    ESP_LOGI(TAG, "regeo: HTTP %d，开始流式读 body", code);
    std::string body = ReadHttpResponseBodyStreaming(http.get());
    http->Close();
    ESP_LOGI(TAG, "regeo HTTP body len=%u", static_cast<unsigned>(body.size()));

    cJSON* root = cJSON_Parse(body.c_str());
    if (root == nullptr) {
        ESP_LOGW(TAG, "regeo: JSON parse failed, body head: %.200s", body.c_str());
        vTaskDelete(nullptr);
        return;
    }
    cJSON* status = cJSON_GetObjectItem(root, "status");
    const bool st_ok = (cJSON_IsString(status) && status->valuestring && strcmp(status->valuestring, "1") == 0) ||
                       (cJSON_IsNumber(status) && status->valueint == 1);
    if (!st_ok) {
        cJSON* info = cJSON_GetObjectItem(root, "info");
        cJSON* infocode = cJSON_GetObjectItem(root, "infocode");
        const char* info_s = (cJSON_IsString(info) && info->valuestring) ? info->valuestring : "";
        char st_desc[48] = "(missing)";
        if (cJSON_IsString(status) && status->valuestring) {
            snprintf(st_desc, sizeof(st_desc), "\"%s\"", status->valuestring);
        } else if (cJSON_IsNumber(status)) {
            snprintf(st_desc, sizeof(st_desc), "%d", status->valueint);
        }
        char ic_desc[32] = "";
        if (cJSON_IsString(infocode) && infocode->valuestring) {
            snprintf(ic_desc, sizeof(ic_desc), "%s", infocode->valuestring);
        } else if (cJSON_IsNumber(infocode)) {
            snprintf(ic_desc, sizeof(ic_desc), "%d", infocode->valueint);
        }
        ESP_LOGW(TAG, "regeo: API status 非成功 (检查 key/配额/参数). status=%s info=%s infocode=%s", st_desc, info_s,
                 ic_desc[0] ? ic_desc : "(none)");
        cJSON_Delete(root);
        vTaskDelete(nullptr);
        return;
    }
    cJSON* regeocode = cJSON_GetObjectItem(root, "regeocode");
    if (!cJSON_IsObject(regeocode)) {
        ESP_LOGW(TAG, "regeo: regeocode 缺失或非对象");
        cJSON_Delete(root);
        vTaskDelete(nullptr);
        return;
    }

    AmapRoadEntry road{};
    const bool have_road = ParseFirstRoadFromRegeocode(regeocode, &road);
    cJSON* jinfo_ok = cJSON_GetObjectItem(root, "info");
    cJSON* jinfocode = cJSON_GetObjectItem(root, "infocode");
    const char* info_ok = (cJSON_IsString(jinfo_ok) && jinfo_ok->valuestring) ? jinfo_ok->valuestring : "";
    char infocode_buf[24] = "";
    JsonScalarToBuf(jinfocode, infocode_buf, sizeof(infocode_buf));

    char phrase[256];
    if (have_road) {
        /* 日志格式对齐高德 roads[] 单条结构 */
        ESP_LOGI(TAG,
                 "{\"id\":\"%s\",\"location\":\"%s\",\"direction\":\"%s\",\"name\":\"%s\",\"distance\":\"%s\"}",
                 road.id, road.location, road.direction, road.name, road.distance);
        ESP_LOGI(TAG, "regeo info=%s infocode=%s", info_ok, infocode_buf[0] ? infocode_buf : "(none)");
        snprintf(phrase, sizeof(phrase), "我们现在在%s。准备出发吧", road.name);
        ESP_LOGI(TAG, "roads 播报: %s", phrase);
    } else {
        cJSON* jfa = cJSON_GetObjectItem(regeocode, "formatted_address");
        if (cJSON_IsString(jfa) && jfa->valuestring && jfa->valuestring[0] != '\0') {
            ESP_LOGI(TAG, "regeo: roads 为空，使用 formatted_address");
            ESP_LOGI(TAG, "formatted_address=\"%s\" info=%s infocode=%s", jfa->valuestring, info_ok,
                     infocode_buf[0] ? infocode_buf : "(none)");
            snprintf(phrase, sizeof(phrase), "我们目前在%s。准备出发吧", jfa->valuestring);
            ESP_LOGI(TAG, "地址播报: %s", phrase);
        } else {
            ESP_LOGW(TAG, "regeo: 无 roads 且无 formatted_address");
            cJSON_Delete(root);
            vTaskDelete(nullptr);
            return;
        }
    }

    cJSON_Delete(root);

    std::string msg = phrase;
    s_amap_regeo_announced.store(true, std::memory_order_release);
    Application::GetInstance().Schedule([msg = std::move(msg)]() {
        Application::GetInstance().Alert("导航", msg.c_str(), "location-dot", Lang::Sounds::OGG_VIBRATION);
    });

    vTaskDelete(nullptr);
}

static void MaybeStartAmapRegeo(double lat_deg, double lon_deg) {
    if (AMAP_WEB_API_KEY[0] == '\0') {
        return;
    }
    if (s_amap_regeo_announced.load(std::memory_order_acquire)) {
        return;
    }
    if (!ShouldQueryAmap(lat_deg, lon_deg)) {
        return;
    }
    auto* param = new RegeoTaskParam{lat_deg, lon_deg};
    if (xTaskCreate(AmapRegeoTask, "amap_regeo", 8192, param, 4, nullptr) != pdPASS) {
        ESP_LOGW(TAG, "regeo: xTaskCreate 失败");
        delete param;
    }
}

void CompactWifiLcdGpsMaybeAmapFromNmea(const char* lat_nmea, char ns, const char* lon_nmea, char ew) {
    double lat = 0;
    double lon = 0;
    if (!NmeaLatToDecimal(lat_nmea, ns, &lat) || !NmeaLonToDecimal(lon_nmea, ew, &lon)) {
        return;
    }
    MaybeStartAmapRegeo(lat, lon);
}
