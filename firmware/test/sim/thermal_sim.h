// StoveDetector — 3D thermal stove & multi-angle MLX90640 camera simulator.
//
// Analytic 3D raycaster with 4x4 subpixel supersampling, Stefan-Boltzmann T^4
// radiometric integration, surface emissivity, 3D occlusion (cookware, cook,
// walls, oven vent), 3x3 optical PSF blur, NETD + OU sensor noise, bad pixels,
// and direct integration with the native C++11 sdcore safety pipeline.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "flagged_pixels.h"
#include "frame.h"
#include "hand_cover.h"
#include "thermal_motion.h"
#include "thermal_observer.h"

namespace sim {

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;

    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }
};

inline double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double length(const Vec3& a) { return std::sqrt(dot(a, a)); }
inline Vec3 normalize(const Vec3& a) {
    const double len = length(a);
    return len > 1e-12 ? (a / len) : Vec3{0.0, 0.0, -1.0};
}

// Deterministic xorshift64* PRNG for repeatable Monte Carlo / noise tests.
struct Rng {
    uint64_t state = 0x9E3779B97F4A7C15ULL;
    bool has_spare = false;
    double spare = 0.0;
    explicit Rng(uint64_t seed = 42) : state(seed ? seed : 0x9E3779B97F4A7C15ULL) {}

    uint64_t nextU64() {
        uint64_t x = state;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        state = x;
        return x * 0x2545F4914F6CDD1DULL;
    }

    double uniform01() { return static_cast<double>(nextU64() >> 11) * (1.0 / 9007199254740992.0); }

    double gauss(double sigma = 1.0) {
        if (has_spare) {
            has_spare = false;
            return spare * sigma;
        }
        double u, v, s;
        do {
            u = 2.0 * uniform01() - 1.0;
            v = 2.0 * uniform01() - 1.0;
            s = u * u + v * v;
        } while (s >= 1.0 || s < 1e-12);
        const double mul = std::sqrt(-2.0 * std::log(s) / s);
        spare = v * mul;
        has_spare = true;
        return u * mul * sigma;
    }
};

struct CameraMount {
    std::string name;
    std::string description;
    Vec3 pos;          // meters, world coords (origin = cooktop center, +X right, +Y back, +Z up)
    Vec3 look_at;      // meters
    double roll_deg = 0.0;
    double fov_h_deg = 110.0;  // MLX90640ESF-BAA wide-angle default (110 x 75 deg)
    double fov_v_deg = 75.0;
    double netd_sigma_c = 0.25;  // per-pixel RMS noise at center (degC)
    double ou_sigma_c = 0.20;    // slow frame-wide correlated drift (degC)
    double ou_tau_s = 5.0;
    double psf_blur = 0.16;      // optical 3x3 crosstalk fraction
    double chess_offset_c = 0.08;  // MLX90640 checkerboard subpage mismatch (degC)
    int supersample = 4;         // NxN subpixel rays per pixel
};

// Seven realistic mounting geometries covering overhead, backsplash, side-wall,
// diagonal corner, far high-wall, rolled ball-socket, and narrow-FOV lenses.
std::vector<CameraMount> defaultCameraMounts();

enum class StovetopType : uint8_t {
    Coil,       // Exposed electric resistance spiral + wide thermal halo + slow residual cooldown
    Induction,  // Cool ceramic glass (zero burner glow/halo; only ferromagnetic cookware heats)
    Gas,        // Raised cast-iron grates + flickering annular flame ring + strong backsplash plume
};

inline const char* stovetopName(StovetopType st) {
    switch (st) {
        case StovetopType::Coil: return "coil";
        case StovetopType::Induction: return "induction";
        case StovetopType::Gas: return "gas";
    }
    return "coil";
}

struct Burner {
    std::string id;  // "FL", "FR", "BL", "BR"
    double x = 0.0;
    double y = 0.0;
    double radius = 0.09;
    double temp_c = 22.0;          // coil surface / glass conduction / gas grate temp
    double emissivity = 0.92;
    double flame_temp_c = 22.0;    // Gas annular flame ring temperature (<= room_temp when off)
    double flame_flicker_c = 0.0;  // Gas flame flicker amplitude (degC)
};

struct Cookware {
    double x = 0.0;
    double y = 0.0;
    double z_base = 0.002;
    double radius = 0.11;
    double height = 0.06;
    double wall_temp_c = 150.0;
    double wall_emissivity = 0.90;
    double top_temp_c = 160.0;
    double top_emissivity = 0.94;
    double liquid_level_frac = 0.75;  // open pot interior recessed from rim
    double rim_width = 0.012;
    double rim_temp_c = 155.0;
    bool has_lid = false;
    double lid_temp_c = 85.0;
    double lid_emissivity = 0.40;
};

struct CookActor {
    bool active = false;
    Vec3 torso_base{0.0, -0.52, -0.25};  // bottom of visible torso cylinder
    double torso_height = 0.65;          // up to z = +0.40 above cooktop
    double torso_radius = 0.17;
    double torso_temp_c = 33.5;          // warm clothing / torso IR signature
    Vec3 head_center{0.0, -0.50, 0.54};
    double head_radius = 0.11;
    double head_temp_c = 35.5;
    bool arm_active = false;
    Vec3 shoulder{0.18, -0.46, 0.34};
    Vec3 hand{0.0, -0.10, 0.14};
    double arm_radius = 0.065;
    double arm_temp_c = 35.5;
};

struct BoxHeatSource {
    bool active = false;
    Vec3 min_pt{0.0, 0.0, 0.0};
    Vec3 max_pt{0.0, 0.0, 0.0};
    double temp_c = 22.0;
    double emissivity = 0.90;
};

struct HandOccluder {
    bool active = false;
    double temp_c = 34.5;
    double spread_c = 0.6;
    double rx = 0.45;  // horizontal semi-axis in [-0.5, 0.5] FOV (~71% FOV palm 2-3 in away)
    double ry = 0.52;  // vertical semi-axis in [-0.5, 0.5] FOV
};

struct KitchenScene {
    StovetopType stovetop = StovetopType::Coil;
    double sim_time_s = 0.0;        // used for deterministic gas flame flicker
    double room_temp_c = 22.0;
    double cooktop_half_w = 0.38;   // 76 cm wide (30" range)
    double cooktop_half_d = 0.30;   // 60 cm deep
    double backsplash_y = 0.32;
    double backsplash_h = 0.70;
    std::array<Burner, 4> burners = {{
        {"FL", -0.18, -0.13, 0.10, 22.0, 0.92, 22.0, 0.0},
        {"FR", +0.18, -0.13, 0.10, 22.0, 0.92, 22.0, 0.0},
        {"BL", -0.18, +0.13, 0.08, 22.0, 0.92, 22.0, 0.0},
        {"BR", +0.18, +0.13, 0.08, 22.0, 0.92, 22.0, 0.0},
    }};
    std::vector<Cookware> cookware;
    BoxHeatSource oven_vent;  // e.g. rear vent on backsplash/top
    BoxHeatSource flare_up;   // e.g. scorching flare-up for MaskGuard test
    CookActor cook;
    HandOccluder hand_over_lens;
};

struct SensorFaults {
    std::vector<int> flagged_bad_indices;  // indices in raw (pre-flip) MLX90640 coordinates
    double glitch_prob_per_frame = 0.0;    // chance of injecting a single-pixel +/- glitch spike
};

struct CameraBasis {
    Vec3 forward;
    Vec3 right;
    Vec3 up;
    double half_w = 1.0;
    double half_h = 1.0;
};

CameraBasis computeCameraBasis(const CameraMount& cam);

// Project a 3D point onto floating-point pixel coordinates (row, col).
// Returns false if behind the camera.
bool projectPoint(const CameraMount& cam, const Vec3& pt, double* out_row, double* out_col);

// Project a 3D axis-aligned box into a clamped sd::MaskRect with optional pixel padding.
// Returns false if none of the box projects in front of the camera or onto the sensor.
bool projectBoxToMaskRect(const CameraMount& cam, const Vec3& bmin, const Vec3& bmax, int pad_px, sd::MaskRect* out);

class ThermalRenderer {
public:
    explicit ThermalRenderer(const CameraMount& cam, uint64_t seed = 1001);

    // Render a 32x24 MLX90640 thermal frame (already vertically oriented like safety.cpp).
    // If faults.flagged_bad_indices is non-empty, simulates the hardware.cpp raw->correctFlagged->flip path.
    void render(const KitchenScene& scene, double dt, float* out_frame, const SensorFaults& faults = SensorFaults{});

    // Render noise-free ground-truth radiometric frame (useful for diagnostics & visibility checks).
    void renderClean(const KitchenScene& scene, float* out_frame) const;

    const CameraMount& camera() const { return cam_; }

    enum class HitKind : uint8_t {
        Room,
        Cooktop,
        Backsplash,
        CookwareWall,
        CookwareRim,
        CookwareLid,
        CookwareTop,
        CookwareInner,
        OvenVent,
        FlareUp,
        CookTorso,
        CookHead,
        CookArm,
    };

    struct StaticHit {
        double t = 1e30;
        double x = 0.0, y = 0.0, z = 0.0;
        HitKind kind = HitKind::Room;
        uint8_t idx = 0;
        uint8_t in_disk_mask = 0;
        float burner_w[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        float flame_w[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        float ambient_off = 0.0f;
    };

private:
    CameraMount cam_;
    CameraBasis basis_;
    Rng rng_;
    double ou_drift_ = 0.0;
    uint32_t frame_idx_ = 0;

    std::vector<Vec3> ray_dirs_;
    float corner_sigma_[sd::kPixels] = {};
    float gauss_lut_[4096] = {};
    mutable uint64_t cached_geom_hash_ = 0;
    mutable double cached_room_temp_c_ = -1e9;
    mutable bool has_geom_cache_ = false;
    mutable std::vector<StaticHit> static_hits_;
    mutable bool pixel_dynamic_[sd::kPixels] = {};
    mutable double pixel_static_t4_[sd::kPixels] = {};

    mutable uint64_t cached_scene_hash_ = 0;
    mutable bool has_clean_cache_ = false;
    mutable float cached_clean_[sd::kPixels] = {};

    void ensureStaticCache(const KitchenScene& scene) const;
    double evalHitT4(const KitchenScene& scene, const StaticHit& hit) const;
};

struct PipelineStep {
    double now = 0.0;
    float hot_temp_c = 0.0f;
    float room_median_c = 22.0f;
    int hot_row = 0;
    int hot_col = 0;
    bool motion = false;
    bool hand_covered = false;
    sd::HandEvent hand_event = sd::HandEvent::None;
    bool mask_guard = false;
    int spikes_sanitized = 0;
    sd::ObserverTelemetry telem{};
};

struct PipelineSummary {
    double first_hot_s = -1.0;
    double alarm_time_s = -1.0;
    double max_apparent_temp_c = -1e9;
    double min_hot_apparent_temp_c = 1e9;
    int motion_events = 0;
    int hand_steps = 0;
    int hand_clears = 0;
    int watching_cooling_flips = 0;
    int cooling_frames = 0;
    int alarm_frames = 0;
    int mask_guard_frames = 0;
    int total_spikes_sanitized = 0;
    sd::Phase final_phase = sd::Phase::Idle;
    double final_tau_est_s = 0.0;
    bool final_active_heat = false;
};

// Runs the exact sdcore safety loop from firmware/src/safety.cpp on rendered 32x24 frames.
class SafetyPipeline {
public:
    explicit SafetyPipeline(const sd::ObserverConfig& ocfg = sd::ObserverConfig(),
                            const sd::MotionConfig& mcfg = sd::MotionConfig(),
                            const sd::HandCoverConfig& hcfg = sd::HandCoverConfig());

    void setMasks(const std::vector<sd::MaskRect>& rects);
    PipelineStep step(float* frame, double now);

    const PipelineSummary& summary() const { return summary_; }
    const sd::ThermalObserver& observer() const { return tracker_.globalObserver(); }
    const sd::HotSpotTracker& tracker() const { return tracker_; }
    const sd::ThermalMotionDetector& motionDetector() const { return motion_det_; }
    const sd::HandCover& handCover() const { return hand_cover_; }
    const sd::AlarmInput& alarmInput() const { return alarm_in_; }

private:
    sd::HotSpotTracker tracker_;
    sd::ThermalMotionDetector motion_det_;
    sd::HandCover hand_cover_;
    sd::AlarmInput alarm_in_;
    bool has_mask_ = false;
    bool mask_[sd::kPixels] = {};
    bool has_prev_phase_ = false;
    sd::Phase prev_phase_ = sd::Phase::Idle;
    PipelineSummary summary_{};
};

}  // namespace sim
