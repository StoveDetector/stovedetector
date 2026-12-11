#pragma once

#include <Arduino.h>
#include <cstdint>

#include "frame.h"
#include "thermal_observer.h"

namespace safety {

enum class WebhookEvent : uint8_t { None = 0, Alarm = 1, Cleared = 2 };

struct Snapshot {
    bool sensor_ok = false;
    float die_temp_c = NAN;
    int flagged_pixels = 0;

    float max_temp_c = 0.0f;
    float room_median_c = 22.0f;
    int hot_row = 0;
    int hot_col = 0;
    bool motion = false;
    bool mask_guard = false;

    sd::ObserverTelemetry telem{};
    double snooze_remaining_s = 0.0;
    uint32_t frame_count = 0;

    uint32_t event_seq = 0;
    WebhookEvent last_event = WebhookEvent::None;
};

void start();
void getSnapshot(Snapshot* out);
bool getFrame(float* out_768, int* hot_row, int* hot_col);
void setSnoozeMinutes(int minutes);  // 0 clears snooze
void triggerTestBeep();
void triggerWifiChime();

}  // namespace safety
