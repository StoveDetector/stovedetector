#include "thermal_sim.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace sim {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kKelvin = 273.15;
constexpr double kInf = 1e30;

inline double tempCtoT4(double temp_c) {
    const double k = std::max(1.0, temp_c + kKelvin);
    const double k2 = k * k;
    return k2 * k2;
}

inline double t4ToTempC(double t4) {
    return std::sqrt(std::sqrt(std::max(1.0, t4))) - kKelvin;
}

inline double surfaceT4(double temp_c, double eps, double env_temp_c) {
    const double e = std::clamp(eps, 0.01, 1.0);
    return e * tempCtoT4(temp_c) + (1.0 - e) * tempCtoT4(env_temp_c);
}

inline uint64_t hashMix(uint64_t h, uint64_t v) {
    h ^= v;
    h *= 1099511628211ULL;
    return h;
}

inline uint64_t hashDouble(uint64_t h, double d) {
    uint64_t bits = 0;
    std::memcpy(&bits, &d, sizeof(bits));
    return hashMix(h, bits);
}

inline uint64_t hashVec3(uint64_t h, const Vec3& v) {
    h = hashDouble(h, v.x);
    h = hashDouble(h, v.y);
    return hashDouble(h, v.z);
}

uint64_t computeGeometryHash(const KitchenScene& s) {
    uint64_t h = 1469598103934665603ULL;
    h = hashMix(h, static_cast<uint64_t>(s.stovetop));
    h = hashDouble(h, s.cooktop_half_w);
    h = hashDouble(h, s.cooktop_half_d);
    h = hashDouble(h, s.backsplash_y);
    h = hashDouble(h, s.backsplash_h);
    for (const auto& b : s.burners) {
        h = hashDouble(h, b.x);
        h = hashDouble(h, b.y);
        h = hashDouble(h, b.radius);
    }
    h = hashMix(h, s.cookware.size());
    for (const auto& cw : s.cookware) {
        h = hashDouble(h, cw.x);
        h = hashDouble(h, cw.y);
        h = hashDouble(h, cw.z_base);
        h = hashDouble(h, cw.radius);
        h = hashDouble(h, cw.height);
        h = hashDouble(h, cw.liquid_level_frac);
        h = hashDouble(h, cw.rim_width);
        h = hashMix(h, cw.has_lid ? 1ULL : 0ULL);
    }
    h = hashMix(h, s.oven_vent.active ? 1ULL : 0ULL);
    if (s.oven_vent.active) {
        h = hashVec3(h, s.oven_vent.min_pt);
        h = hashVec3(h, s.oven_vent.max_pt);
    }
    h = hashMix(h, s.flare_up.active ? 1ULL : 0ULL);
    if (s.flare_up.active) {
        h = hashVec3(h, s.flare_up.min_pt);
        h = hashVec3(h, s.flare_up.max_pt);
    }
    return h;
}

uint64_t computeFullSceneHash(const KitchenScene& s, uint64_t geom_hash) {
    uint64_t h = geom_hash;
    h = hashDouble(h, s.room_temp_c);
    bool any_flicker = false;
    for (const auto& b : s.burners) {
        h = hashDouble(h, b.temp_c);
        h = hashDouble(h, b.emissivity);
        h = hashDouble(h, b.flame_temp_c);
        h = hashDouble(h, b.flame_flicker_c);
        if (b.flame_flicker_c > 0.0 && b.flame_temp_c > s.room_temp_c + 5.0) any_flicker = true;
    }
    if (any_flicker) h = hashDouble(h, s.sim_time_s);
    for (const auto& cw : s.cookware) {
        h = hashDouble(h, cw.wall_temp_c);
        h = hashDouble(h, cw.wall_emissivity);
        h = hashDouble(h, cw.top_temp_c);
        h = hashDouble(h, cw.top_emissivity);
        h = hashDouble(h, cw.rim_temp_c);
        h = hashDouble(h, cw.lid_temp_c);
        h = hashDouble(h, cw.lid_emissivity);
    }
    if (s.oven_vent.active) {
        h = hashDouble(h, s.oven_vent.temp_c);
        h = hashDouble(h, s.oven_vent.emissivity);
    }
    if (s.flare_up.active) {
        h = hashDouble(h, s.flare_up.temp_c);
        h = hashDouble(h, s.flare_up.emissivity);
    }
    h = hashMix(h, s.cook.active ? 1ULL : 0ULL);
    if (s.cook.active) {
        h = hashVec3(h, s.cook.torso_base);
        h = hashDouble(h, s.cook.torso_height);
        h = hashDouble(h, s.cook.torso_radius);
        h = hashDouble(h, s.cook.torso_temp_c);
        h = hashVec3(h, s.cook.head_center);
        h = hashDouble(h, s.cook.head_radius);
        h = hashDouble(h, s.cook.head_temp_c);
        h = hashMix(h, s.cook.arm_active ? 1ULL : 0ULL);
        if (s.cook.arm_active) {
            h = hashVec3(h, s.cook.shoulder);
            h = hashVec3(h, s.cook.hand);
            h = hashDouble(h, s.cook.arm_radius);
            h = hashDouble(h, s.cook.arm_temp_c);
        }
    }
    h = hashMix(h, s.hand_over_lens.active ? 1ULL : 0ULL);
    if (s.hand_over_lens.active) {
        h = hashDouble(h, s.hand_over_lens.temp_c);
        h = hashDouble(h, s.hand_over_lens.spread_c);
    }
    return h;
}

using Hit = ThermalRenderer::StaticHit;
using HitKind = ThermalRenderer::HitKind;

inline void considerHit(Hit& best, const Vec3& orig, const Vec3& dir, double t, HitKind kind, uint8_t idx = 0) {
    if (t > 1e-4 && t < best.t) {
        best.t = t;
        best.x = orig.x + t * dir.x;
        best.y = orig.y + t * dir.y;
        best.z = orig.z + t * dir.z;
        best.kind = kind;
        best.idx = idx;
    }
}

void intersectSphere(const Vec3& orig, const Vec3& dir, const Vec3& center, double radius, HitKind kind, Hit& best) {
    const Vec3 oc = orig - center;
    const double b = dot(oc, dir);
    const double c = dot(oc, oc) - radius * radius;
    const double disc = b * b - c;
    if (disc < 0.0) return;
    const double sq = std::sqrt(disc);
    const double t0 = -b - sq;
    if (t0 > 1e-4) {
        considerHit(best, orig, dir, t0, kind);
    } else {
        const double t1 = -b + sq;
        if (t1 > 1e-4) considerHit(best, orig, dir, t1, kind);
    }
}

void intersectCapsule(const Vec3& orig, const Vec3& dir, const Vec3& a, const Vec3& b, double radius, HitKind kind,
                      Hit& best) {
    intersectSphere(orig, dir, a, radius, kind, best);
    intersectSphere(orig, dir, b, radius, kind, best);

    const Vec3 ab = b - a;
    const double len = length(ab);
    if (len < 1e-6) return;
    const Vec3 u = ab / len;

    const Vec3 w = orig - a;
    const Vec3 d_perp = dir - u * dot(dir, u);
    const Vec3 w_perp = w - u * dot(w, u);
    const double qa = dot(d_perp, d_perp);
    if (qa < 1e-12) return;
    const double qb = dot(d_perp, w_perp);
    const double qc = dot(w_perp, w_perp) - radius * radius;
    const double disc = qb * qb - qa * qc;
    if (disc < 0.0) return;
    const double sq = std::sqrt(disc);
    const double roots[2] = {(-qb - sq) / qa, (-qb + sq) / qa};
    for (double t : roots) {
        if (t <= 1e-4 || t >= best.t) continue;
        const double h = dot((orig + dir * t) - a, u);
        if (h >= 0.0 && h <= len) {
            considerHit(best, orig, dir, t, kind);
        }
    }
}

void intersectAABB(const Vec3& orig, const Vec3& dir, const Vec3& bmin, const Vec3& bmax, HitKind kind, Hit& best) {
    double tmin = -kInf;
    double tmax = kInf;

    const double o[3] = {orig.x, orig.y, orig.z};
    const double d[3] = {dir.x, dir.y, dir.z};
    const double lo[3] = {bmin.x, bmin.y, bmin.z};
    const double hi[3] = {bmax.x, bmax.y, bmax.z};

    for (int i = 0; i < 3; ++i) {
        if (std::fabs(d[i]) < 1e-12) {
            if (o[i] < lo[i] || o[i] > hi[i]) return;
        } else {
            double t1 = (lo[i] - o[i]) / d[i];
            double t2 = (hi[i] - o[i]) / d[i];
            if (t1 > t2) std::swap(t1, t2);
            tmin = std::max(tmin, t1);
            tmax = std::min(tmax, t2);
            if (tmin > tmax) return;
        }
    }
    const double t = (tmin > 1e-4) ? tmin : tmax;
    if (t > 1e-4) considerHit(best, orig, dir, t, kind);
}

void intersectVerticalCylinder(const Vec3& orig, const Vec3& dir, double cx, double cy, double z0, double z1,
                               double radius, HitKind kind, Hit& best) {
    const double ox = orig.x - cx;
    const double oy = orig.y - cy;
    const double qa = dir.x * dir.x + dir.y * dir.y;
    if (qa > 1e-12) {
        const double qb = ox * dir.x + oy * dir.y;
        const double qc = ox * ox + oy * oy - radius * radius;
        const double disc = qb * qb - qa * qc;
        if (disc >= 0.0) {
            const double sq = std::sqrt(disc);
            const double t0 = (-qb - sq) / qa;
            if (t0 > 1e-4 && t0 < best.t) {
                const double z = orig.z + t0 * dir.z;
                if (z >= z0 && z <= z1) considerHit(best, orig, dir, t0, kind);
            }
        }
    }
    if (std::fabs(dir.z) > 1e-12) {
        const double t_top = (z1 - orig.z) / dir.z;
        if (t_top > 1e-4 && t_top < best.t) {
            const double x = orig.x + t_top * dir.x - cx;
            const double y = orig.y + t_top * dir.y - cy;
            if (x * x + y * y <= radius * radius) considerHit(best, orig, dir, t_top, kind);
        }
    }
}

void intersectCookware(const Vec3& orig, const Vec3& dir, const Cookware& cw, uint8_t idx, Hit& best) {
    const double z0 = cw.z_base;
    const double z1 = cw.z_base + cw.height;
    const double ox = orig.x - cw.x;
    const double oy = orig.y - cw.y;
    const double r_in = std::max(0.005, cw.radius - cw.rim_width);
    const double z_liq = z0 + cw.height * std::clamp(cw.liquid_level_frac, 0.05, 0.99);

    // 1. Outer cylindrical wall
    const double qa = dir.x * dir.x + dir.y * dir.y;
    if (qa > 1e-12) {
        const double qb = ox * dir.x + oy * dir.y;
        const double qc = ox * ox + oy * oy - cw.radius * cw.radius;
        const double disc = qb * qb - qa * qc;
        if (disc >= 0.0) {
            const double sq = std::sqrt(disc);
            const double t0 = (-qb - sq) / qa;
            if (t0 > 1e-4 && t0 < best.t) {
                const double z = orig.z + t0 * dir.z;
                if (z >= z0 && z <= z1) considerHit(best, orig, dir, t0, HitKind::CookwareWall, idx);
            }
        }
    }

    // 2. Top plane (rim + lid)
    if (std::fabs(dir.z) > 1e-12) {
        const double t_top = (z1 - orig.z) / dir.z;
        if (t_top > 1e-4 && t_top < best.t) {
            const double x = orig.x + t_top * dir.x - cw.x;
            const double y = orig.y + t_top * dir.y - cw.y;
            const double r2 = x * x + y * y;
            if (r2 <= cw.radius * cw.radius) {
                if (r2 >= r_in * r_in) {
                    considerHit(best, orig, dir, t_top, HitKind::CookwareRim, idx);
                } else if (cw.has_lid) {
                    considerHit(best, orig, dir, t_top, HitKind::CookwareLid, idx);
                }
            }
        }
    }

    // 3. Open pot recessed cavity (liquid/food surface + warm inner wall)
    if (!cw.has_lid) {
        if (std::fabs(dir.z) > 1e-12) {
            const double t_liq = (z_liq - orig.z) / dir.z;
            if (t_liq > 1e-4 && t_liq < best.t) {
                const double x = orig.x + t_liq * dir.x - cw.x;
                const double y = orig.y + t_liq * dir.y - cw.y;
                if (x * x + y * y <= r_in * r_in) {
                    considerHit(best, orig, dir, t_liq, HitKind::CookwareTop, idx);
                }
            }
        }
        if (qa > 1e-12) {
            const double qb = ox * dir.x + oy * dir.y;
            const double qc = ox * ox + oy * oy - r_in * r_in;
            const double disc = qb * qb - qa * qc;
            if (disc >= 0.0) {
                const double sq = std::sqrt(disc);
                const double t1 = (-qb + sq) / qa;
                if (t1 > 1e-4 && t1 < best.t) {
                    const double z = orig.z + t1 * dir.z;
                    if (z >= z_liq && z <= z1) {
                        considerHit(best, orig, dir, t1, HitKind::CookwareInner, idx);
                    }
                }
            }
        }
    }
}

void intersectCooktopPlane(const Vec3& orig, const Vec3& dir, Hit& best) {
    if (std::fabs(dir.z) < 1e-12) return;
    const double t = (0.0 - orig.z) / dir.z;
    if (t <= 1e-4 || t >= best.t) return;
    considerHit(best, orig, dir, t, HitKind::Cooktop);
}

void intersectBacksplash(const Vec3& orig, const Vec3& dir, const KitchenScene& scene, Hit& best) {
    if (std::fabs(dir.y) < 1e-12) return;
    const double t = (scene.backsplash_y - orig.y) / dir.y;
    if (t <= 1e-4 || t >= best.t) return;
    const double x = orig.x + t * dir.x;
    const double z = orig.z + t * dir.z;
    if (z < 0.0 || z > scene.backsplash_h || std::fabs(x) > 1.2) return;
    considerHit(best, orig, dir, t, HitKind::Backsplash);
}

}  // namespace

std::vector<CameraMount> defaultCameraMounts() {
    return {
        {
            "hood_overhead",
            "Under range hood, steep overhead (~84 deg pitch, 0.72 m height, 110x75 deg BAA)",
            {0.00, +0.05, 0.72},
            {0.00, -0.02, 0.00},
            0.0,
            110.0,
            75.0,
        },
        {
            "backsplash_high",
            "High backsplash wall mount (~60 deg pitch, 0.62 m height, 110x75 deg BAA)",
            {0.00, +0.30, 0.62},
            {0.00, -0.05, 0.00},
            0.0,
            110.0,
            75.0,
        },
        {
            "side_wall_left",
            "Left side cabinet/wall oblique mount (~39 deg pitch, 0.88 m dist, 110x75 deg BAA)",
            {-0.68, -0.05, 0.56},
            {+0.02, 0.00, 0.00},
            0.0,
            110.0,
            75.0,
        },
        {
            "corner_cabinet",
            "Upper-right corner cabinet diagonal mount (~46 deg pitch, 0.91 m dist, 110x75 deg BAA)",
            {+0.55, +0.28, 0.65},
            {-0.02, -0.04, 0.00},
            0.0,
            110.0,
            75.0,
        },
        {
            "high_ceiling_far",
            "Far high wall mount (~1.22 m dist, small pixel footprint, 110x75 deg BAA)",
            {+0.20, +0.32, 1.15},
            {0.00, -0.04, 0.00},
            0.0,
            110.0,
            75.0,
        },
        {
            "rolled_angled",
            "Off-level ball-socket wall mount (18 deg roll, left-back offset, 110x75 deg BAA)",
            {-0.42, +0.26, 0.58},
            {0.00, -0.02, 0.00},
            18.0,
            110.0,
            75.0,
        },
        {
            "narrow_fov_hood",
            "High ceiling/hood mount with narrow-angle MLX90640ESF-BAB (55x35 deg, 1.10 m height)",
            {0.00, +0.10, 1.10},
            {0.00, 0.00, 0.00},
            0.0,
            55.0,
            35.0,
        },
    };
}

CameraBasis computeCameraBasis(const CameraMount& cam) {
    CameraBasis b;
    b.forward = normalize(cam.look_at - cam.pos);
    const Vec3 world_up = (std::fabs(b.forward.z) > 0.99) ? Vec3{0.0, 1.0, 0.0} : Vec3{0.0, 0.0, 1.0};
    const Vec3 right0 = normalize(cross(b.forward, world_up));
    const Vec3 up0 = normalize(cross(right0, b.forward));

    const double roll = cam.roll_deg * kDegToRad;
    const double cr = std::cos(roll);
    const double sr = std::sin(roll);
    b.right = right0 * cr + up0 * sr;
    b.up = up0 * cr - right0 * sr;
    b.half_w = std::tan(0.5 * cam.fov_h_deg * kDegToRad);
    b.half_h = std::tan(0.5 * cam.fov_v_deg * kDegToRad);
    return b;
}

bool projectPoint(const CameraMount& cam, const Vec3& pt, double* out_row, double* out_col) {
    const CameraBasis b = computeCameraBasis(cam);
    const Vec3 rel = pt - cam.pos;
    const double z_cam = dot(rel, b.forward);
    if (z_cam <= 1e-4) return false;
    const double u = dot(rel, b.right) / z_cam;
    const double v = dot(rel, b.up) / z_cam;
    const double col = (u / (2.0 * b.half_w) + 0.5) * static_cast<double>(sd::kCols) - 0.5;
    const double row = (0.5 - v / (2.0 * b.half_h)) * static_cast<double>(sd::kRows) - 0.5;
    if (out_row) *out_row = row;
    if (out_col) *out_col = col;
    return true;
}

bool projectBoxToMaskRect(const CameraMount& cam, const Vec3& bmin, const Vec3& bmax, int pad_px, sd::MaskRect* out) {
    double r_lo = 1e9, r_hi = -1e9, c_lo = 1e9, c_hi = -1e9;
    bool any = false;
    for (int ix = 0; ix < 2; ++ix) {
        for (int iy = 0; iy < 2; ++iy) {
            for (int iz = 0; iz < 2; ++iz) {
                const Vec3 corner{ix ? bmax.x : bmin.x, iy ? bmax.y : bmin.y, iz ? bmax.z : bmin.z};
                double r = 0.0, c = 0.0;
                if (projectPoint(cam, corner, &r, &c)) {
                    r_lo = std::min(r_lo, r);
                    r_hi = std::max(r_hi, r);
                    c_lo = std::min(c_lo, c);
                    c_hi = std::max(c_hi, c);
                    any = true;
                }
            }
        }
    }
    if (!any) return false;
    int r1 = static_cast<int>(std::floor(r_lo)) - pad_px;
    int r2 = static_cast<int>(std::ceil(r_hi)) + pad_px;
    int c1 = static_cast<int>(std::floor(c_lo)) - pad_px;
    int c2 = static_cast<int>(std::ceil(c_hi)) + pad_px;
    if (r2 < 0 || r1 >= sd::kRows || c2 < 0 || c1 >= sd::kCols) return false;
    out->r1 = std::clamp(r1, 0, sd::kRows - 1);
    out->r2 = std::clamp(r2, 0, sd::kRows - 1);
    out->c1 = std::clamp(c1, 0, sd::kCols - 1);
    out->c2 = std::clamp(c2, 0, sd::kCols - 1);
    return true;
}

ThermalRenderer::ThermalRenderer(const CameraMount& cam, uint64_t seed)
    : cam_(cam), basis_(computeCameraBasis(cam)), rng_(seed) {
    for (int i = 0; i < 4096; ++i) gauss_lut_[i] = static_cast<float>(rng_.gauss(1.0));
    const int ss = std::max(1, cam_.supersample);
    ray_dirs_.resize(static_cast<size_t>(sd::kPixels * ss * ss));
    size_t idx = 0;
    for (int r = 0; r < sd::kRows; ++r) {
        const double nr = (static_cast<double>(r) / (sd::kRows - 1)) - 0.5;
        for (int c = 0; c < sd::kCols; ++c) {
            const double nc = (static_cast<double>(c) / (sd::kCols - 1)) - 0.5;
            corner_sigma_[r * sd::kCols + c] =
                static_cast<float>(cam_.netd_sigma_c * (1.0 + 0.6 * (nr * nr + nc * nc)));
            for (int sr = 0; sr < ss; ++sr) {
                const double fr = (static_cast<double>(r) + (static_cast<double>(sr) + 0.5) / ss) / sd::kRows;
                const double v = (0.5 - fr) * 2.0 * basis_.half_h;
                for (int sc = 0; sc < ss; ++sc) {
                    const double fc = (static_cast<double>(c) + (static_cast<double>(sc) + 0.5) / ss) / sd::kCols;
                    const double u = (fc - 0.5) * 2.0 * basis_.half_w;
                    ray_dirs_[idx++] = normalize(basis_.forward + basis_.right * u + basis_.up * v);
                }
            }
        }
    }
}

void ThermalRenderer::ensureStaticCache(const KitchenScene& scene) const {
    const uint64_t ghash = computeGeometryHash(scene);
    if (has_geom_cache_ && ghash == cached_geom_hash_ && scene.room_temp_c == cached_room_temp_c_) return;

    cached_geom_hash_ = ghash;
    cached_room_temp_c_ = scene.room_temp_c;
    has_geom_cache_ = true;
    static_hits_.resize(ray_dirs_.size());

    const int ss = std::max(1, cam_.supersample);
    const int n_rays = ss * ss;
    const double inv_n = 1.0 / static_cast<double>(n_rays);

    size_t i = 0;
    for (int p = 0; p < sd::kPixels; ++p) {
        bool dyn = false;
        double static_t4 = 0.0;
        for (int k = 0; k < n_rays; ++k, ++i) {
            const Vec3& dir = ray_dirs_[i];
            Hit best;
            intersectCooktopPlane(cam_.pos, dir, best);
            intersectBacksplash(cam_.pos, dir, scene, best);
            for (size_t cw_i = 0; cw_i < scene.cookware.size(); ++cw_i) {
                intersectCookware(cam_.pos, dir, scene.cookware[cw_i], static_cast<uint8_t>(cw_i), best);
            }
            if (scene.oven_vent.active) {
                intersectAABB(cam_.pos, dir, scene.oven_vent.min_pt, scene.oven_vent.max_pt, HitKind::OvenVent, best);
            }
            if (scene.flare_up.active) {
                intersectAABB(cam_.pos, dir, scene.flare_up.min_pt, scene.flare_up.max_pt, HitKind::FlareUp, best);
            }

            if (best.kind == HitKind::Cooktop) {
                if (std::fabs(best.x) <= scene.cooktop_half_w && std::fabs(best.y) <= scene.cooktop_half_d) {
                    for (int bi = 0; bi < 4; ++bi) {
                        const auto& b = scene.burners[static_cast<size_t>(bi)];
                        const double d = std::hypot(best.x - b.x, best.y - b.y);
                        if (scene.stovetop == StovetopType::Coil) {
                            if (d <= b.radius) {
                                const double frac = d / std::max(1e-4, b.radius);
                                best.burner_w[bi] = static_cast<float>(1.0 - 0.08 * frac * frac);
                                best.in_disk_mask |= static_cast<uint8_t>(1u << bi);
                                dyn = true;
                            } else {
                                const double excess_d = d - b.radius;
                                if (excess_d < 0.14) {
                                    best.burner_w[bi] = static_cast<float>(
                                        0.42 * std::exp(-(excess_d * excess_d) / (2.0 * 0.042 * 0.042)));
                                    dyn = true;
                                }
                            }
                        } else if (scene.stovetop == StovetopType::Induction) {
                            // Cool ceramic glass: only gentle conduction directly beneath/adjacent to cookware
                            if (d <= b.radius) {
                                const double frac = d / std::max(1e-4, b.radius);
                                best.burner_w[bi] = static_cast<float>(1.0 - 0.25 * frac * frac);
                                best.in_disk_mask |= static_cast<uint8_t>(1u << bi);
                                dyn = true;
                            } else {
                                const double excess_d = d - b.radius;
                                if (excess_d < 0.035) {
                                    best.burner_w[bi] = static_cast<float>(
                                        0.10 * std::exp(-(excess_d * excess_d) / (2.0 * 0.014 * 0.014)));
                                    dyn = true;
                                }
                            }
                        } else {
                            // Gas: hot cast-iron grate pad + annular flame ring licking around burner/pan edge
                            const double grate_r = b.radius * 1.25;
                            if (d <= grate_r) {
                                const double frac = d / std::max(1e-4, grate_r);
                                best.burner_w[bi] = static_cast<float>(0.95 - 0.20 * frac * frac);
                                best.in_disk_mask |= static_cast<uint8_t>(1u << bi);
                                dyn = true;
                            } else {
                                const double excess_d = d - grate_r;
                                if (excess_d < 0.12) {
                                    best.burner_w[bi] = static_cast<float>(
                                        0.30 * std::exp(-(excess_d * excess_d) / (2.0 * 0.038 * 0.038)));
                                    dyn = true;
                                }
                            }
                            // Annular flame crown centered around r = 1.05 * radius (peeks out under skillet!)
                            const double r_ring = b.radius * 1.05;
                            const double dr = d - r_ring;
                            if (std::fabs(dr) < 0.055) {
                                const double fw = std::exp(-(dr * dr) / (2.0 * 0.022 * 0.022));
                                if (fw > 0.05) {
                                    best.flame_w[bi] = static_cast<float>(fw);
                                    dyn = true;
                                }
                            }
                        }
                    }
                } else {
                    best.ambient_off = static_cast<float>(0.3 * std::sin(best.x * 3.0) * std::cos(best.y * 3.0));
                }
                static_t4 += surfaceT4(scene.room_temp_c + best.ambient_off, 0.92, scene.room_temp_c);
            } else if (best.kind == HitKind::Backsplash) {
                const double plume_gain = (scene.stovetop == StovetopType::Gas)
                                              ? 0.24
                                              : ((scene.stovetop == StovetopType::Induction) ? 0.03 : 0.12);
                const double z_scale = (scene.stovetop == StovetopType::Gas) ? 0.35 : 0.25;
                const double z_decay = std::exp(-best.z / z_scale);
                for (int bi = 0; bi < 4; ++bi) {
                    const auto& b = scene.burners[static_cast<size_t>(bi)];
                    if (b.y > 0.0) {
                        const double dx = best.x - b.x;
                        const double w = plume_gain * std::exp(-(dx * dx) / (2.0 * 0.11 * 0.11)) * z_decay;
                        if (w > 1e-3) {
                            best.burner_w[bi] = static_cast<float>(w);
                            dyn = true;
                        }
                    }
                }
                static_t4 += surfaceT4(scene.room_temp_c, 0.90, scene.room_temp_c);
            } else if (best.kind == HitKind::Room) {
                static_t4 += tempCtoT4(scene.room_temp_c);
            } else {
                dyn = true;
            }
            static_hits_[i] = best;
        }
        pixel_dynamic_[p] = dyn;
        pixel_static_t4_[p] = static_t4 * inv_n;
    }
}

double ThermalRenderer::evalHitT4(const KitchenScene& scene, const StaticHit& hit) const {
    switch (hit.kind) {
        case HitKind::Room:
            return tempCtoT4(scene.room_temp_c);
        case HitKind::Cooktop: {
            double max_bt = scene.room_temp_c + hit.ambient_off;
            double eps = 0.92;
            for (int bi = 0; bi < 4; ++bi) {
                const float w = hit.burner_w[bi];
                if (w <= 0.0f) continue;
                const auto& b = scene.burners[static_cast<size_t>(bi)];
                const double bt = scene.room_temp_c + (b.temp_c - scene.room_temp_c) * static_cast<double>(w);
                if (bt > max_bt) {
                    max_bt = bt;
                    eps = (hit.in_disk_mask & (1u << bi)) ? b.emissivity : 0.92;
                }
            }
            double best_t4 = surfaceT4(max_bt, eps, scene.room_temp_c);

            // Gas annular flame emission (moderate band-integrated IR emissivity + realistic 4 Hz flicker)
            if (scene.stovetop == StovetopType::Gas) {
                for (int bi = 0; bi < 4; ++bi) {
                    const float fw = hit.flame_w[bi];
                    if (fw <= 0.0f) continue;
                    const auto& b = scene.burners[static_cast<size_t>(bi)];
                    if (b.flame_temp_c <= scene.room_temp_c + 5.0) continue;
                    double ft = b.flame_temp_c;
                    if (b.flame_flicker_c > 0.0) {
                        const double rip =
                            0.6 * std::sin(scene.sim_time_s * 11.3 + bi * 1.7 + hit.x * 24.0) +
                            0.4 * std::cos(scene.sim_time_s * 17.9 + bi * 2.3 + hit.y * 22.0);
                        ft += b.flame_flicker_c * rip;
                    }
                    const double local_ft = scene.room_temp_c + (ft - scene.room_temp_c) * static_cast<double>(fw);
                    const double flame_t4 = surfaceT4(local_ft, 0.55, scene.room_temp_c);
                    if (flame_t4 > best_t4) best_t4 = flame_t4;
                }
            }
            return best_t4;
        }
        case HitKind::Backsplash: {
            double temp = scene.room_temp_c;
            for (int bi = 0; bi < 4; ++bi) {
                const float w = hit.burner_w[bi];
                if (w <= 0.0f) continue;
                const auto& b = scene.burners[static_cast<size_t>(bi)];
                const double src = (scene.stovetop == StovetopType::Gas)
                                       ? std::max(b.temp_c, b.flame_temp_c * 0.70)
                                       : b.temp_c;
                if (src > scene.room_temp_c + 5.0) {
                    temp = std::max(temp, scene.room_temp_c + (src - scene.room_temp_c) * static_cast<double>(w));
                }
            }
            return surfaceT4(temp, 0.90, scene.room_temp_c);
        }
        case HitKind::CookwareWall: {
            const auto& cw = scene.cookware[hit.idx];
            return surfaceT4(cw.wall_temp_c, cw.wall_emissivity, scene.room_temp_c);
        }
        case HitKind::CookwareRim: {
            const auto& cw = scene.cookware[hit.idx];
            return surfaceT4(cw.rim_temp_c, cw.wall_emissivity, scene.room_temp_c);
        }
        case HitKind::CookwareLid: {
            const auto& cw = scene.cookware[hit.idx];
            return surfaceT4(cw.lid_temp_c, cw.lid_emissivity, scene.room_temp_c);
        }
        case HitKind::CookwareTop: {
            const auto& cw = scene.cookware[hit.idx];
            return surfaceT4(cw.top_temp_c, cw.top_emissivity, scene.room_temp_c);
        }
        case HitKind::CookwareInner: {
            const auto& cw = scene.cookware[hit.idx];
            return surfaceT4(0.5 * (cw.wall_temp_c + cw.top_temp_c), cw.wall_emissivity, scene.room_temp_c);
        }
        case HitKind::OvenVent:
            return surfaceT4(scene.oven_vent.temp_c, scene.oven_vent.emissivity, scene.room_temp_c);
        case HitKind::FlareUp:
            return surfaceT4(scene.flare_up.temp_c, scene.flare_up.emissivity, scene.room_temp_c);
        case HitKind::CookTorso:
            return surfaceT4(scene.cook.torso_temp_c, 0.96, scene.room_temp_c);
        case HitKind::CookHead:
            return surfaceT4(scene.cook.head_temp_c, 0.98, scene.room_temp_c);
        case HitKind::CookArm:
            return surfaceT4(scene.cook.arm_temp_c, 0.98, scene.room_temp_c);
    }
    return tempCtoT4(scene.room_temp_c);
}

void ThermalRenderer::renderClean(const KitchenScene& scene, float* out_frame) const {
    ensureStaticCache(scene);
    const uint64_t shash = computeFullSceneHash(scene, cached_geom_hash_);
    if (has_clean_cache_ && shash == cached_scene_hash_) {
        std::memcpy(out_frame, cached_clean_, sizeof(cached_clean_));
        return;
    }

    if (scene.hand_over_lens.active) {
        for (int r = 0; r < sd::kRows; ++r) {
            for (int c = 0; c < sd::kCols; ++c) {
                const double nr = (static_cast<double>(r) / (sd::kRows - 1)) - 0.5;
                const double nc = (static_cast<double>(c) / (sd::kCols - 1)) - 0.5;
                const double dist2 = nr * nr + nc * nc;
                const double t_hand = scene.hand_over_lens.temp_c - scene.hand_over_lens.spread_c * dist2;
                cached_clean_[r * sd::kCols + c] = static_cast<float>(t_hand);
            }
        }
        cached_scene_hash_ = shash;
        has_clean_cache_ = true;
        std::memcpy(out_frame, cached_clean_, sizeof(cached_clean_));
        return;
    }

    double rad[sd::kPixels];
    const int ss = std::max(1, cam_.supersample);
    const int n_rays = ss * ss;
    const double inv_n = 1.0 / static_cast<double>(n_rays);

    size_t ray_idx = 0;
    for (int p = 0; p < sd::kPixels; ++p) {
        if (!scene.cook.active && !pixel_dynamic_[p]) {
            rad[p] = pixel_static_t4_[p];
            ray_idx += static_cast<size_t>(n_rays);
            continue;
        }
        double accum_t4 = 0.0;
        for (int k = 0; k < n_rays; ++k, ++ray_idx) {
            Hit h = static_hits_[ray_idx];
            if (scene.cook.active) {
                const Vec3& dir = ray_dirs_[ray_idx];
                intersectVerticalCylinder(cam_.pos, dir, scene.cook.torso_base.x, scene.cook.torso_base.y,
                                          scene.cook.torso_base.z, scene.cook.torso_base.z + scene.cook.torso_height,
                                          scene.cook.torso_radius, HitKind::CookTorso, h);
                intersectSphere(cam_.pos, dir, scene.cook.head_center, scene.cook.head_radius, HitKind::CookHead, h);
                if (scene.cook.arm_active) {
                    intersectCapsule(cam_.pos, dir, scene.cook.shoulder, scene.cook.hand, scene.cook.arm_radius,
                                     HitKind::CookArm, h);
                }
            }
            accum_t4 += evalHitT4(scene, h);
        }
        rad[p] = accum_t4 * inv_n;
    }

    const double blur = std::clamp(cam_.psf_blur, 0.0, 0.5);
    if (blur > 1e-6) {
        const double w_center = 1.0 - blur;
        const double w_edge = blur * (0.75 / 4.0);
        const double w_corner = blur * (0.25 / 4.0);
        for (int r = 0; r < sd::kRows; ++r) {
            for (int c = 0; c < sd::kCols; ++c) {
                double sum = 0.0;
                for (int dr = -1; dr <= 1; ++dr) {
                    const int rr = std::clamp(r + dr, 0, sd::kRows - 1);
                    for (int dc = -1; dc <= 1; ++dc) {
                        const int cc = std::clamp(c + dc, 0, sd::kCols - 1);
                        double w = w_corner;
                        if (dr == 0 && dc == 0)
                            w = w_center;
                        else if (dr == 0 || dc == 0)
                            w = w_edge;
                        sum += w * rad[rr * sd::kCols + cc];
                    }
                }
                cached_clean_[r * sd::kCols + c] = static_cast<float>(t4ToTempC(sum));
            }
        }
    } else {
        for (int i = 0; i < sd::kPixels; ++i) {
            cached_clean_[i] = static_cast<float>(t4ToTempC(rad[i]));
        }
    }

    cached_scene_hash_ = shash;
    has_clean_cache_ = true;
    std::memcpy(out_frame, cached_clean_, sizeof(cached_clean_));
}

void ThermalRenderer::render(const KitchenScene& scene, double dt, float* out_frame, const SensorFaults& faults) {
    renderClean(scene, out_frame);

    if (cam_.ou_sigma_c > 0.0 && dt > 0.0) {
        const double a = std::exp(-dt / std::max(0.1, cam_.ou_tau_s));
        ou_drift_ = a * ou_drift_ + std::sqrt(std::max(0.0, 1.0 - a * a)) * cam_.ou_sigma_c * rng_.gauss(1.0);
    }

    const double chess_sign = (frame_idx_ & 1u) ? 1.0 : -1.0;
    frame_idx_++;

    const float drift_f = static_cast<float>(ou_drift_);
    const float chess_f = static_cast<float>(chess_sign * cam_.chess_offset_c);
    for (int r = 0; r < sd::kRows; ++r) {
        const int row_off = r * sd::kCols;
        for (int c = 0; c < sd::kCols; ++c) {
            const int p = row_off + c;
            const float pixel_noise = corner_sigma_[p] * gauss_lut_[rng_.nextU64() & 4095u];
            const float chess = (((r + c) & 1) ? chess_f : -chess_f);
            out_frame[p] += drift_f + pixel_noise + chess;
        }
    }

    if (!faults.flagged_bad_indices.empty()) {
        float raw[sd::kPixels];
        for (int r = 0; r < sd::kRows; ++r) {
            const int dst = (sd::kRows - 1 - r) * sd::kCols;
            std::memcpy(&raw[dst], &out_frame[r * sd::kCols], sd::kCols * sizeof(float));
        }

        uint16_t eeprom[sd::kPixels];
        for (int i = 0; i < sd::kPixels; ++i) eeprom[i] = 0x0002;
        for (int idx : faults.flagged_bad_indices) {
            if (idx >= 0 && idx < sd::kPixels) {
                eeprom[idx] = 0x0001;
                raw[idx] = -200.0f;
            }
        }
        sd::FlaggedPixels fp;
        if (sd::findFlagged(eeprom, &fp)) {
            sd::correctFlagged(raw, fp);
        }
        for (int r = 0; r < sd::kRows; ++r) {
            const int src = (sd::kRows - 1 - r) * sd::kCols;
            std::memcpy(&out_frame[r * sd::kCols], &raw[src], sd::kCols * sizeof(float));
        }
    }

    if (faults.glitch_prob_per_frame > 0.0 && rng_.uniform01() < faults.glitch_prob_per_frame) {
        const int idx = static_cast<int>(rng_.nextU64() % sd::kPixels);
        out_frame[idx] = (rng_.nextU64() & 1u) ? 999.0f : -150.0f;
    }
}

SafetyPipeline::SafetyPipeline(const sd::ObserverConfig& ocfg, const sd::MotionConfig& mcfg,
                               const sd::HandCoverConfig& hcfg)
    : obs_(ocfg), obs2_(ocfg), motion_det_(mcfg), hand_cover_(hcfg) {}

void SafetyPipeline::setMasks(const std::vector<sd::MaskRect>& rects) {
    if (rects.empty()) {
        has_mask_ = false;
        std::fill(mask_, mask_ + sd::kPixels, false);
    } else {
        sd::buildMask(rects, mask_);
        has_mask_ = true;
    }
}

PipelineStep SafetyPipeline::step(float* frame, double now) {
    PipelineStep out;
    out.now = now;

    out.spikes_sanitized = sd::sanitizeFrame(frame);
    summary_.total_spikes_sanitized += out.spikes_sanitized;

    out.room_median_c = sd::frameMedian(frame);

    out.hand_event = hand_cover_.update(frame, now);
    out.hand_covered = hand_cover_.covered();
    if (out.hand_event == sd::HandEvent::Step) summary_.hand_steps++;
    if (out.hand_event == sd::HandEvent::Clear) summary_.hand_clears++;

    out.motion = !out.hand_covered && motion_det_.update(frame);
    if (out.motion) {
        if (obs_.isRunning()) obs_.resetTimer(now);
        if (obs2_.isRunning()) obs2_.resetTimer(now);
        summary_.motion_events++;
    }

    float hot_temp = 0.0f;
    int hot_r = 0, hot_c = 0;
    const bool have_hot = alarm_in_.update(frame, has_mask_ ? mask_ : nullptr, now, &hot_temp, &hot_r, &hot_c);
    out.hot_temp_c = hot_temp;
    out.hot_row = hot_r;
    out.hot_col = hot_c;
    out.mask_guard = alarm_in_.guarding();
    if (out.mask_guard) summary_.mask_guard_frames++;

    if (have_hot) {
        float temp2 = out.room_median_c;
        int r2 = -1, c2 = -1;
        const bool* active_mask = alarm_in_.guarding() ? nullptr : (has_mask_ ? mask_ : nullptr);
        const bool has_sec = initialized_ &&
            secondary_.find(frame, active_mask, hot_r, hot_c,
                            static_cast<float>(obs_.cfg.hot_threshold) - 15.0f, 5, &temp2, &r2, &c2);
        if (initialized_ && has_sec && temp2 >= obs_.cfg.hot_threshold &&
            obs_.isRunning() && obs2_.isRunning() && (now - obs2_.timer_start) >= 10.0 &&
            obs1_r_ >= 0 && obs2_r_ >= 0) {
            const int d1_sq = (hot_r - obs1_r_) * (hot_r - obs1_r_) + (hot_c - obs1_c_) * (hot_c - obs1_c_);
            const int d2_sq = (hot_r - obs2_r_) * (hot_r - obs2_r_) + (hot_c - obs2_c_) * (hot_c - obs2_c_);
            if (d2_sq <= 16 && d1_sq >= 25) {
                std::swap(obs_, obs2_);
                std::swap(obs1_r_, obs2_r_);
                std::swap(obs1_c_, obs2_c_);
            }
        }
        initialized_ = sd::stepObserver(obs_, alarm_in_, initialized_, hot_temp, now);
        if (initialized_) {
            const float sec_t = has_sec ? temp2 : out.room_median_c;
            if (!obs2_init_) {
                obs2_.initState(sec_t, now);
                obs2_init_ = true;
            } else {
                if (alarm_in_.changed()) obs2_.rebase(sec_t, now);
                obs2_.update(sec_t, now);
            }
            if (has_sec && temp2 >= obs_.cfg.hot_threshold) {
                obs2_r_ = r2;
                obs2_c_ = c2;
            } else if (!obs2_.isRunning()) {
                obs2_r_ = -1;
                obs2_c_ = -1;
            }
        }
        obs1_r_ = hot_r;
        obs1_c_ = hot_c;
    }

    const auto phaseRank = [](sd::Phase ph) {
        switch (ph) {
            case sd::Phase::Alarm: return 3;
            case sd::Phase::Watching: return 2;
            case sd::Phase::Cooling: return 1;
            default: return 0;
        }
    };
    const sd::ObserverTelemetry t1 = obs_.telemetry(now);
    const sd::ObserverTelemetry t2 = obs2_.telemetry(now);
    const bool use_obs2 = initialized_ && (
        phaseRank(t2.phase) > phaseRank(t1.phase) ||
        (t2.phase == sd::Phase::Watching && t1.phase == sd::Phase::Watching &&
         t2.remaining_s >= 0.0 && t2.remaining_s < t1.remaining_s));
    out.telem = use_obs2 ? t2 : t1;
    const sd::Phase p = out.telem.phase;

    if (have_hot) {
        summary_.max_apparent_temp_c = std::max(summary_.max_apparent_temp_c, static_cast<double>(hot_temp));
        if (hot_temp >= obs_.cfg.hot_threshold) {
            if (summary_.first_hot_s < 0.0) summary_.first_hot_s = now;
            summary_.min_hot_apparent_temp_c =
                std::min(summary_.min_hot_apparent_temp_c, static_cast<double>(hot_temp));
        }
    }

    if (has_prev_phase_ && p != prev_phase_) {
        if ((p == sd::Phase::Watching && prev_phase_ == sd::Phase::Cooling) ||
            (p == sd::Phase::Cooling && prev_phase_ == sd::Phase::Watching)) {
            summary_.watching_cooling_flips++;
        }
    }
    prev_phase_ = p;
    has_prev_phase_ = true;

    if (p == sd::Phase::Cooling) summary_.cooling_frames++;
    if (p == sd::Phase::Alarm) {
        summary_.alarm_frames++;
        if (summary_.alarm_time_s < 0.0) summary_.alarm_time_s = now;
    }

    summary_.final_phase = p;
    summary_.final_tau_est_s = out.telem.tau_est_s;
    summary_.final_active_heat = out.telem.active_heat;
    return out;
}

}  // namespace sim
