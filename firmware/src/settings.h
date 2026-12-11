#pragma once

#include <Arduino.h>

#include "config.h"
#include "frame.h"

namespace settings {

struct Data {
    int hot_c = SD_HOT_DEFAULT_C;
    int timeout_s = SD_TIMEOUT_DEFAULT_S;
    int room_c = SD_ROOM_DEFAULT_C;
    int buzzer_vol = SD_BUZZER_VOL_DEFAULT;
    int buzzer_hz = SD_BUZZER_HZ;
    bool buzzer_active = false;
    char webhook_url[SD_WEBHOOK_URL_MAX] = {};
    sd::MaskRect masks[sd::kMaxMasks] = {};
    int mask_count = 0;
};

void begin();
Data get();
bool tryGet(Data* out);  // non-blocking for Core 1 safety task
bool save(const Data& in);
void formatMasks(const sd::MaskRect* rects, int count, char* buf, size_t buf_len);
int parseMasks(const char* str, sd::MaskRect* out, int max_out);

}  // namespace settings
