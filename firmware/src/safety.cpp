#include "safety.h"

#include <cmath>
#include <cstring>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include "config.h"
#include "hand_cover.h"
#include "hardware.h"
#include "settings.h"
#include "thermal_motion.h"

namespace safety {

namespace {

// Survives crash / watchdog resets so an unattended stove never gets free extra
// countdown time across a reboot. Cleared on cold power-on or when idle.
constexpr uint32_t kRtcMagic = 0x53444F31UL;  // "SDO1"
struct RtcCarry {
    uint32_t magic;
    double elapsed_s;
    sd::ObserverCarryState carry;
    uint32_t checksum;
};
RTC_NOINIT_ATTR RtcCarry rtc_carry;

uint32_t fnv1a(const void* data, size_t len) {
    const uint8_t* p = static_cast<const uint8_t*>(data);
    uint32_t h = 2166136261u;
    for (size_t i = 0; i < len; ++i) h = (h ^ p[i]) * 16777619u;
    return h;
}

bool loadRtcCarry(double* elapsed_out, sd::ObserverCarryState* carry_out) {
    const esp_reset_reason_t r = esp_reset_reason();
    if (r == ESP_RST_POWERON || r == ESP_RST_BROWNOUT) {
        rtc_carry.magic = 0;
        return false;
    }
    if (rtc_carry.magic != kRtcMagic) return false;
    const uint32_t expected = fnv1a(&rtc_carry, sizeof(RtcCarry) - sizeof(uint32_t));
    if (rtc_carry.checksum != expected) return false;
    if (!std::isfinite(rtc_carry.elapsed_s) || rtc_carry.elapsed_s <= 0.0 || rtc_carry.elapsed_s > 86400.0) {
        return false;
    }
    *elapsed_out = rtc_carry.elapsed_s;
    *carry_out = rtc_carry.carry;
    rtc_carry.magic = 0;  // consume once
    return true;
}

void saveRtcCarry(const sd::ThermalObserver& obs, double now) {
    if (!obs.isRunning()) {
        rtc_carry.magic = 0;
        return;
    }
    rtc_carry.magic = kRtcMagic;
    rtc_carry.elapsed_s = obs.elapsed(now);
    rtc_carry.carry = obs.carryState();
    rtc_carry.checksum = fnv1a(&rtc_carry, sizeof(RtcCarry) - sizeof(uint32_t));
}

SemaphoreHandle_t snap_mu = nullptr;
Snapshot shared_snap;
float shared_frame[sd::kPixels] = {};
int shared_hot_r = 0, shared_hot_c = 0;
bool has_shared_frame = false;

volatile int pending_snooze_min = -1;  // >= 0 means web requested snooze update
volatile bool pending_test_beep = false;
volatile bool pending_wifi_chime = false;

double nowSeconds() { return static_cast<double>(esp_timer_get_time()) * 1e-6; }

void safetyTask(void*) {
    esp_task_wdt_init(SD_WATCHDOG_S, true);
    esp_task_wdt_add(nullptr);

    settings::Data cfg = settings::get();

    sd::ObserverConfig ocfg;
    ocfg.hot_threshold = cfg.hot_c;
    ocfg.duration = cfg.timeout_s;
    ocfg.room_temp_c = cfg.room_c;
    // Keep large fixed buffers in static BSS rather than on the task stack.
    static sd::HotSpotTracker tracker(ocfg);
    static sd::ThermalMotionDetector motion_det;
    static sd::HandCover hand_cover;
    static sd::AlarmInput alarm_in;
    static bool mask[sd::kPixels] = {};
    sd::buildMask(cfg.masks, cfg.mask_count, mask);

    bool sensor_ok = hw::thermalBegin();
    if (sensor_ok) {
        hw::chime(hw::Chime::Watching, cfg.buzzer_vol, cfg.buzzer_active);
    }

    double carry_elapsed = 0.0;
    sd::ObserverCarryState carry_state{};
    bool have_carry = loadRtcCarry(&carry_elapsed, &carry_state);
    if (have_carry) {
        Serial.printf("[safety] restored RTC carry (elapsed=%.1fs)\n", carry_elapsed);
    }

    static float frame[sd::kPixels];
    bool was_alarm = false;
    double snooze_until = 0.0;
    double last_buzz = -1e9;
    double last_fault_chirp = -1e9;
    double last_retry = 0.0;
    double last_log = 0.0;
    uint32_t frame_count = 0;
    uint32_t event_seq = 0;
    WebhookEvent last_event = WebhookEvent::None;
    int read_failures = 0;

    const TickType_t period = pdMS_TO_TICKS(1000 / SD_THERMAL_HZ);
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        esp_task_wdt_reset();
        const double now = nowSeconds();

        // Pick up any updated settings without blocking Core 1.
        settings::Data next_cfg;
        if (settings::tryGet(&next_cfg)) {
            cfg = next_cfg;
            ocfg.hot_threshold = cfg.hot_c;
            ocfg.duration = cfg.timeout_s;
            ocfg.room_temp_c = cfg.room_c;
            tracker.setConfig(ocfg);
            sd::buildMask(cfg.masks, cfg.mask_count, mask);
        }

        // Apply web snooze / test-beep requests.
        const int req_snooze = pending_snooze_min;
        if (req_snooze >= 0) {
            pending_snooze_min = -1;
            if (req_snooze == 0) {
                snooze_until = 0.0;
                hw::alarmOnChime(cfg.buzzer_vol, cfg.buzzer_active);
            } else {
                snooze_until = now + static_cast<double>(req_snooze) * 60.0;
                hw::ackBeeps(1, false, cfg.buzzer_vol, cfg.buzzer_active);
            }
        }
        if (pending_test_beep) {
            pending_test_beep = false;
            hw::buzz(1, cfg.buzzer_vol, cfg.buzzer_hz, cfg.buzzer_active);
        }
        if (pending_wifi_chime) {
            pending_wifi_chime = false;
            hw::chime(hw::Chime::WiFi, cfg.buzzer_vol, cfg.buzzer_active);
        }

        if (!sensor_ok) {
            if (now - last_retry >= 5.0) {
                last_retry = now;
                sensor_ok = hw::thermalBegin();
                if (sensor_ok) {
                    read_failures = 0;
                    hw::chime(hw::Chime::Watching, cfg.buzzer_vol, cfg.buzzer_active);
                }
            }
            if (!sensor_ok && now - last_fault_chirp >= SD_FAULT_CHIRP_S) {
                last_fault_chirp = now;
                hw::faultChirp(cfg.buzzer_vol, cfg.buzzer_active);
            }
            if (snap_mu && xSemaphoreTake(snap_mu, 0) == pdTRUE) {
                shared_snap.sensor_ok = false;
                shared_snap.die_temp_c = NAN;
                shared_snap.snooze_remaining_s = (snooze_until > now) ? (snooze_until - now) : 0.0;
                xSemaphoreGive(snap_mu);
            }
            vTaskDelayUntil(&last_wake, period);
            continue;
        }

        if (!hw::thermalRead(frame)) {
            if (++read_failures >= 10) {
                Serial.println("[safety] 10 consecutive read failures; resetting sensor");
                sensor_ok = false;
                last_retry = now;
            }
            vTaskDelayUntil(&last_wake, period);
            continue;
        }
        read_failures = 0;
        frame_count++;

        sd::sanitizeFrame(frame);
        const float room_med = sd::frameMedian(frame);

        // Hand-over-sensor snooze / double-tap unsnooze.
        const sd::HandEvent hand_ev = hand_cover.update(frame, now);
        if (hand_ev == sd::HandEvent::Step) {
            const int steps = hand_cover.holdSteps();
            double add_s = static_cast<double>(steps) * SD_HAND_SNOOZE_STEP_S;
            bool maxed = false;
            if (add_s >= SD_HAND_SNOOZE_MAX_S) {
                add_s = SD_HAND_SNOOZE_MAX_S;
                maxed = true;
            }
            snooze_until = now + add_s;
            hw::ackBeeps(steps, maxed, cfg.buzzer_vol, cfg.buzzer_active);
            Serial.printf("[safety] hand snooze -> %.0f min\n", add_s / 60.0);
        } else if (hand_ev == sd::HandEvent::Clear) {
            snooze_until = 0.0;
            hw::alarmOnChime(cfg.buzzer_vol, cfg.buzzer_active);
            Serial.println("[safety] hand double-tap -> snooze cleared");
        }

        const bool motion = !hand_cover.covered() && motion_det.update(frame);
        if (motion) tracker.resetTimers(now);

        float hot_temp = 0.0f;
        int hot_r = 0, hot_c = 0;
        const bool have_hot = alarm_in.update(frame, cfg.mask_count > 0 ? mask : nullptr, now, &hot_temp, &hot_r, &hot_c);
        if (have_hot) {
            const bool* active_mask = alarm_in.guarding() ? nullptr : (cfg.mask_count > 0 ? mask : nullptr);
            tracker.update(frame, active_mask, false, alarm_in.changed(), hot_temp, hot_r, hot_c, room_med, now);
            if (have_carry && tracker.restorePrimaryElapsed(carry_elapsed, now, &carry_state)) {
                have_carry = false;
            }
        }

        const sd::HotSpotSummary sum = tracker.summarize(now, room_med);
        saveRtcCarry(tracker.winningObserver(now, room_med), now);

        const sd::ObserverTelemetry telem = sum.telemetry;
        const bool snoozed = snooze_until > now;
        const bool is_alarm = (telem.phase == sd::Phase::Alarm);

        if (is_alarm && !was_alarm) {
            event_seq++;
            last_event = WebhookEvent::Alarm;
            Serial.printf("[safety] ALARM! max=%.1fC excess=%.1fC elapsed=%.0fs\n", hot_temp, telem.excess_c,
                          telem.elapsed_s);
        } else if (!is_alarm && was_alarm) {
            event_seq++;
            last_event = WebhookEvent::Cleared;
            Serial.println("[safety] alarm cleared");
        }
        was_alarm = is_alarm;

        if (is_alarm && !snoozed && (now - last_buzz >= SD_ALERT_INTERVAL_S)) {
            last_buzz = now;
            hw::buzz(SD_BUZZER_BEEPS, cfg.buzzer_vol, cfg.buzzer_hz, cfg.buzzer_active);
        }

        if (now - last_log >= 10.0) {
            last_log = now;
            Serial.printf("[safety] phase=%s max=%.1fC room=%.1fC die=%.1fC tau=%.0fs rem=%.0fs frames=%lu\n",
                          sd::phaseName(telem.phase), hot_temp, room_med, hw::thermalDieTemp(),
                          std::isfinite(telem.tau_est_s) ? telem.tau_est_s : -1.0, telem.remaining_s,
                          static_cast<unsigned long>(frame_count));
        }

        // Publish snapshot for Core 0 web dashboard without ever blocking Core 1.
        if (snap_mu && xSemaphoreTake(snap_mu, 0) == pdTRUE) {
            shared_snap.sensor_ok = true;
            shared_snap.die_temp_c = hw::thermalDieTemp();
            shared_snap.flagged_pixels = hw::flaggedPixels();
            shared_snap.max_temp_c = hot_temp;
            shared_snap.room_median_c = room_med;
            shared_snap.hot_row = hot_r;
            shared_snap.hot_col = hot_c;
            shared_snap.motion = motion;
            shared_snap.mask_guard = alarm_in.guarding();
            shared_snap.telem = telem;
            shared_snap.snooze_remaining_s = snoozed ? (snooze_until - now) : 0.0;
            shared_snap.frame_count = frame_count;
            shared_snap.event_seq = event_seq;
            shared_snap.last_event = last_event;

            std::memcpy(shared_frame, frame, sizeof(shared_frame));
            shared_hot_r = hot_r;
            shared_hot_c = hot_c;
            has_shared_frame = true;
            xSemaphoreGive(snap_mu);
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

}  // namespace

void start() {
    snap_mu = xSemaphoreCreateMutex();
    xTaskCreatePinnedToCore(safetyTask, "safety", 16384, nullptr, 2, nullptr, 1);
}

void getSnapshot(Snapshot* out) {
    if (snap_mu && xSemaphoreTake(snap_mu, pdMS_TO_TICKS(50)) == pdTRUE) {
        *out = shared_snap;
        xSemaphoreGive(snap_mu);
    }
}

bool getFrame(float* out_768, int* hot_row, int* hot_col) {
    bool ok = false;
    if (snap_mu && xSemaphoreTake(snap_mu, pdMS_TO_TICKS(50)) == pdTRUE) {
        if (has_shared_frame) {
            std::memcpy(out_768, shared_frame, sizeof(shared_frame));
            if (hot_row) *hot_row = shared_hot_r;
            if (hot_col) *hot_col = shared_hot_c;
            ok = true;
        }
        xSemaphoreGive(snap_mu);
    }
    return ok;
}

void setSnoozeMinutes(int minutes) {
    pending_snooze_min = constrain(minutes, 0, SD_WEB_SNOOZE_MAX_MIN);
}

void triggerTestBeep() { pending_test_beep = true; }
void triggerWifiChime() { pending_wifi_chime = true; }

}  // namespace safety
