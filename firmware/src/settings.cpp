#include "settings.h"

#include <Preferences.h>
#include <cstdio>
#include <cstring>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace settings {

namespace {
Preferences prefs;
SemaphoreHandle_t mu = nullptr;
Data current;

Data clamp(Data d) {
    d.hot_c = constrain(d.hot_c, SD_HOT_MIN_C, SD_HOT_MAX_C);
    d.timeout_s = constrain(d.timeout_s, SD_TIMEOUT_MIN_S, SD_TIMEOUT_MAX_S);
    d.room_c = constrain(d.room_c, SD_ROOM_MIN_C, SD_ROOM_MAX_C);
    d.buzzer_vol = constrain(d.buzzer_vol, 0, 100);
    d.buzzer_hz = constrain(d.buzzer_hz, 500, 4000);
    d.webhook_url[SD_WEBHOOK_URL_MAX - 1] = '\0';
    if (d.mask_count < 0) d.mask_count = 0;
    if (d.mask_count > sd::kMaxMasks) d.mask_count = sd::kMaxMasks;
    // Cap total masked area so detection cannot be silently disabled.
    while (d.mask_count > 0 &&
           sd::maskedCount(d.masks, d.mask_count) * 100 > sd::kPixels * SD_MASK_MAX_COVERAGE_PCT) {
        d.mask_count--;
    }
    return d;
}
}  // namespace

void formatMasks(const sd::MaskRect* rects, int count, char* buf, size_t buf_len) {
    size_t pos = 0;
    buf[0] = '\0';
    for (int i = 0; i < count && pos + 16 < buf_len; ++i) {
        pos += (size_t)snprintf(buf + pos, buf_len - pos, "%s%d,%d,%d,%d", i ? ";" : "", rects[i].r1, rects[i].r2,
                                rects[i].c1, rects[i].c2);
    }
}

int parseMasks(const char* str, sd::MaskRect* out, int max_out) {
    if (!str || !*str) return 0;
    int count = 0;
    const char* p = str;
    while (*p && count < max_out) {
        int r1, r2, c1, c2;
        if (sscanf(p, "%d,%d,%d,%d", &r1, &r2, &c1, &c2) == 4) {
            out[count++] = {r1, r2, c1, c2};
        }
        const char* semi = strchr(p, ';');
        if (!semi) break;
        p = semi + 1;
    }
    return count;
}

void begin() {
    mu = xSemaphoreCreateMutex();
    prefs.begin("sd_oss", false);

    Data d;
    d.hot_c = prefs.getInt("hot_c", SD_HOT_DEFAULT_C);
    d.timeout_s = prefs.getInt("timeout_s", SD_TIMEOUT_DEFAULT_S);
    d.room_c = prefs.getInt("room_c", SD_ROOM_DEFAULT_C);
    d.buzzer_vol = prefs.getInt("bvol", SD_BUZZER_VOL_DEFAULT);
    d.buzzer_hz = prefs.getInt("bhz", SD_BUZZER_HZ);
    d.buzzer_active = prefs.getBool("bact", false);

    String url = prefs.isKey("webhook") ? prefs.getString("webhook", "") : String();
    strncpy(d.webhook_url, url.c_str(), SD_WEBHOOK_URL_MAX - 1);
    d.webhook_url[SD_WEBHOOK_URL_MAX - 1] = '\0';

    String masks = prefs.isKey("masks") ? prefs.getString("masks", "") : String();
    d.mask_count = parseMasks(masks.c_str(), d.masks, sd::kMaxMasks);

    current = clamp(d);
    Serial.printf("[settings] hot=%dC timeout=%ds room=%dC buzzer=%d%%/%dHz\n", current.hot_c, current.timeout_s,
                  current.room_c, current.buzzer_vol, current.buzzer_hz);
}

Data get() {
    Data copy;
    if (mu && xSemaphoreTake(mu, pdMS_TO_TICKS(100)) == pdTRUE) {
        copy = current;
        xSemaphoreGive(mu);
    } else {
        copy = current;
    }
    return copy;
}

bool tryGet(Data* out) {
    if (!mu || xSemaphoreTake(mu, 0) != pdTRUE) return false;
    *out = current;
    xSemaphoreGive(mu);
    return true;
}

bool save(const Data& in) {
    const Data clean = clamp(in);
    if (!mu || xSemaphoreTake(mu, pdMS_TO_TICKS(200)) != pdTRUE) return false;

    prefs.putInt("hot_c", clean.hot_c);
    prefs.putInt("timeout_s", clean.timeout_s);
    prefs.putInt("room_c", clean.room_c);
    prefs.putInt("bvol", clean.buzzer_vol);
    prefs.putInt("bhz", clean.buzzer_hz);
    prefs.putBool("bact", clean.buzzer_active);
    prefs.putString("webhook", clean.webhook_url);

    char mask_buf[160];
    formatMasks(clean.masks, clean.mask_count, mask_buf, sizeof(mask_buf));
    prefs.putString("masks", mask_buf);

    current = clean;
    xSemaphoreGive(mu);
    return true;
}

}  // namespace settings
