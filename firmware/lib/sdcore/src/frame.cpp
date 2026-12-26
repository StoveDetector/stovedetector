#include "frame.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace sd {

namespace {

// numpy np.pad(mode="edge") index clamp.
inline int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

// np.median on a flat array: mean of the two middle values for even counts.
// Sorts v[0..n) in place.
float medianOf(float* v, int n) {
    if (n == 0) return 22.0f;
    std::sort(v, v + n);
    if (n % 2 == 1) return v[n / 2];
    // numpy computes the mean in float64 then the result is cast by np.where
    // into float32 — do the same arithmetic.
    return static_cast<float>((static_cast<double>(v[n / 2 - 1]) + static_cast<double>(v[n / 2])) / 2.0);
}

void neighbourhood(const float* f, int r, int c, float out[9]) {
    int k = 0;
    for (int i = -1; i <= 1; ++i)
        for (int j = -1; j <= 1; ++j)
            out[k++] = f[clampi(r + i, 0, kRows - 1) * kCols + clampi(c + j, 0, kCols - 1)];
}

}  // namespace

int sanitizeFrame(float* frame) {
    // One scratch frame for both stages, on the stack: first the good pixels
    // (sorted for the stage-1 median), then the stage-1 snapshot for stage 2.
    // It used to be a heap vector; a malloc that fails here — because the
    // network task is mid-download, say — would abort the safety task and
    // reboot the unit, resetting the unattended-stove timer.
    float snap[kPixels];

    // Stage 1: hard floor/ceiling (and non-finite) -> median of good pixels.
    int n_good = 0;
    bool any_bad = false;
    for (int i = 0; i < kPixels; ++i) {
        const float v = frame[i];
        if (v > 700.0f || v < -50.0f || !std::isfinite(v)) {
            any_bad = true;
        } else {
            snap[n_good++] = v;
        }
    }
    if (any_bad) {
        const float fill = medianOf(snap, n_good);
        for (int i = 0; i < kPixels; ++i) {
            const float v = frame[i];
            if (v > 700.0f || v < -50.0f || !std::isfinite(v)) frame[i] = fill;
        }
    }

    // Stage 2: isolated spikes. Decide on the stage-1 frame, then write, exactly
    // like the vectorised numpy (np.where builds a new array from the old one).
    std::copy(frame, frame + kPixels, snap);
    int spikes = 0;
    float nb[9];
    for (int r = 0; r < kRows; ++r) {
        for (int c = 0; c < kCols; ++c) {
            neighbourhood(snap, r, c, nb);
            std::sort(nb, nb + 9);
            const float second_highest = nb[7];
            const float gap = snap[r * kCols + c] - second_highest;
            if (gap > 150.0f) {
                frame[r * kCols + c] = nb[4];  // 3x3 median (np.median of 9 = 5th value)
                ++spikes;
            }
        }
    }
    return spikes;
}

void buildMask(const std::vector<MaskRect>& rects, bool* mask) {
    buildMask(rects.data(), (int)rects.size(), mask);
}

void buildMask(const MaskRect* rects, int n, bool* mask) {
    std::fill(mask, mask + kPixels, false);
    for (int i = 0; i < n; ++i) {
        const MaskRect& rect = rects[i];
        int r1 = rect.r1, r2 = rect.r2, c1 = rect.c1, c2 = rect.c2;
        if (r2 < r1) std::swap(r1, r2);
        if (c2 < c1) std::swap(c1, c2);
        r1 = std::max(0, r1);
        r2 = std::min(kRows - 1, r2);
        c1 = std::max(0, c1);
        c2 = std::min(kCols - 1, c2);
        if (r1 > r2 || c1 > c2) continue;
        for (int r = r1; r <= r2; ++r)
            for (int c = c1; c <= c2; ++c) mask[r * kCols + c] = true;
    }
}

int maskedCount(const MaskRect* rects, int n) {
    bool m[kPixels];
    buildMask(rects, n, m);
    int count = 0;
    for (int i = 0; i < kPixels; ++i) count += m[i];
    return count;
}

bool maskedMax(const float* frame, const bool* mask, float* out_temp, int* out_row, int* out_col) {
    int best = -1;
    float best_val = -std::numeric_limits<float>::infinity();
    for (int i = 0; i < kPixels; ++i) {
        if (mask && mask[i]) continue;
        // np.argmax returns the FIRST maximum in row-major order.
        if (best < 0 || frame[i] > best_val) {
            best = i;
            best_val = frame[i];
        }
    }
    if (best < 0 || !std::isfinite(best_val)) return false;
    *out_temp = best_val;
    *out_row = best / kCols;
    *out_col = best % kCols;
    return true;
}

bool SecondaryHotSpot::find(const float* frame, const bool* mask, int r1, int c1,
                            float cut_c, int min_dist_px, float* out_temp, int* out_row, int* out_col) {
    if (r1 < 0 || r1 >= kRows || c1 < 0 || c1 >= kCols) return false;
    std::fill(vis_, vis_ + kPixels, false);
    int head = 0, tail = 0;
    const uint16_t start = static_cast<uint16_t>(r1 * kCols + c1);
    vis_[start] = true;
    queue_[tail++] = start;
    while (head < tail) {
        const int idx = queue_[head++];
        const int r = idx / kCols;
        const int c = idx % kCols;
        for (int dr = -1; dr <= 1; ++dr) {
            const int nr = r + dr;
            if (nr < 0 || nr >= kRows) continue;
            for (int dc = -1; dc <= 1; ++dc) {
                const int nc = c + dc;
                if (nc < 0 || nc >= kCols) continue;
                const int nidx = nr * kCols + nc;
                if (vis_[nidx] || (mask && mask[nidx])) continue;
                if (frame[nidx] >= cut_c) {
                    vis_[nidx] = true;
                    queue_[tail++] = static_cast<uint16_t>(nidx);
                }
            }
        }
    }
    const int min_d2 = min_dist_px * min_dist_px;
    int best = -1;
    float best_val = -std::numeric_limits<float>::infinity();
    for (int i = 0; i < kPixels; ++i) {
        if (vis_[i] || (mask && mask[i])) continue;
        const int dr = (i / kCols) - r1;
        const int dc = (i % kCols) - c1;
        if (dr * dr + dc * dc < min_d2) continue;
        if (best < 0 || frame[i] > best_val) {
            best = i;
            best_val = frame[i];
        }
    }
    if (best < 0 || !std::isfinite(best_val)) return false;
    *out_temp = best_val;
    *out_row = best / kCols;
    *out_col = best % kCols;
    return true;
}

double computeCoolEtaS(double temp_c, double ambient_c, double hot_c, double tau_s) {
    if (!std::isfinite(tau_s) || tau_s <= 0.0 || tau_s > 12000.0) return -1.0;
    if (temp_c <= hot_c) return 0.0;
    const double num = temp_c - ambient_c;
    const double den = hot_c - ambient_c;
    if (den <= 2.0 || num <= den) return 0.0;
    return tau_s * std::log(num / den);
}

HotSpotTracker::HotSpotTracker(const ObserverConfig& cfg) : cfg_(cfg), global_obs_(cfg) {
    for (int k = 0; k < kMaxHotSpots; ++k) {
        obs_[k] = ThermalObserver(cfg_);
        active_[k] = false;
        init_[k] = false;
        r_[k] = -1;
        c_[k] = -1;
        spawn_time_[k] = 0.0;
    }
}

void HotSpotTracker::setConfig(const ObserverConfig& cfg) {
    cfg_ = cfg;
    global_obs_.cfg = cfg_;
    for (int k = 0; k < kMaxHotSpots; ++k) {
        obs_[k].cfg = cfg_;
    }
}

void HotSpotTracker::setThresholds(double primary_hot_c, double secondary_hot_c) {
    cfg_.hot_threshold = secondary_hot_c;
    global_obs_.cfg.hot_threshold = primary_hot_c;
    obs_[0].cfg.hot_threshold = primary_hot_c;
    for (int k = 1; k < kMaxHotSpots; ++k) {
        obs_[k].cfg.hot_threshold = secondary_hot_c;
    }
}

void HotSpotTracker::resetTimers(double now) {
    if (global_obs_.isRunning()) global_obs_.resetTimer(now);
    for (int k = 0; k < kMaxHotSpots; ++k) {
        if ((active_[k] || k == 0) && obs_[k].isRunning()) {
            obs_[k].resetTimer(now);
        }
    }
}

bool HotSpotTracker::restorePrimaryElapsed(double elapsed, double now, const ObserverCarryState* carry) {
    bool restored = false;
    if (global_obs_.isRunning()) {
        global_obs_.restoreElapsed(elapsed, now, carry);
        restored = true;
    }
    if (obs_[0].isRunning()) {
        obs_[0].restoreElapsed(elapsed, now, carry);
        restored = true;
    } else {
        for (int k = 1; k < kMaxHotSpots; ++k) {
            if (active_[k] && obs_[k].isRunning()) {
                obs_[k].restoreElapsed(elapsed, now, carry);
                restored = true;
                break;
            }
        }
    }
    return restored;
}

int HotSpotTracker::findPeaks(const float* frame, const bool* mask, float floor_c, int min_dist_px, float tol_c,
                              HotPeak* out, int max_k, const HotPeak* forced_primary) {
    if (max_k <= 0) return 0;
    std::fill(basin_, basin_ + kPixels, static_cast<int8_t>(-1));
    int count = 0;
    const int min_d2 = min_dist_px * min_dist_px;
    const int drs[4] = {-1, 1, 0, 0};
    const int dcs[4] = {0, 0, -1, 1};

    for (int k = 0; k < max_k; ++k) {
        int best_i = -1;
        float best_t = floor_c;
        if (k == 0 && forced_primary != nullptr &&
            forced_primary->row >= 0 && forced_primary->row < kRows &&
            forced_primary->col >= 0 && forced_primary->col < kCols &&
            std::isfinite(forced_primary->temp) && forced_primary->temp > floor_c) {
            best_i = forced_primary->row * kCols + forced_primary->col;
            best_t = forced_primary->temp;
        } else {
            for (int i = 0; i < kPixels; ++i) {
                if (basin_[i] >= 0 || (mask && mask[i])) continue;
                const float t = frame[i];
                if (!std::isfinite(t) || !(t > best_t)) continue;
                const int r = i / kCols;
                const int c = i % kCols;
                bool too_close = false;
                for (int j = 0; j < count; ++j) {
                    const int dr = r - out[j].row;
                    const int dc = c - out[j].col;
                    if (dr * dr + dc * dc < min_d2) {
                        too_close = true;
                        break;
                    }
                }
                if (too_close) continue;
                best_t = t;
                best_i = i;
            }
        }
        if (best_i < 0) break;
        const int pr = best_i / kCols;
        const int pc = best_i % kCols;
        const int8_t p_idx = static_cast<int8_t>(count);
        out[count++] = HotPeak{best_t, pr, pc};

        // 4-connected downhill watershed BFS: flows down cooling sides and stops
        // dead at thermal valleys between neighboring burners/pots.
        int head = 0, tail = 0;
        basin_[best_i] = p_idx;
        queue_[tail++] = static_cast<uint16_t>(best_i);
        while (head < tail) {
            const int u = queue_[head++];
            const int ur = u / kCols;
            const int uc = u % kCols;
            const float ut = frame[u];
            for (int d = 0; d < 4; ++d) {
                const int nr = ur + drs[d];
                const int nc = uc + dcs[d];
                if (nr < 0 || nr >= kRows || nc < 0 || nc >= kCols) continue;
                const int v = nr * kCols + nc;
                if (basin_[v] >= 0 || (mask && mask[v])) continue;
                const float vt = frame[v];
                const float tol = std::max(tol_c, 0.08f * std::max(0.0f, ut - floor_c));
                if (std::isfinite(vt) && vt >= floor_c && vt <= ut + tol) {
                    basin_[v] = p_idx;
                    queue_[tail++] = static_cast<uint16_t>(v);
                }
            }
        }
    }
    return count;
}

namespace {

float localUnmaskedMax3x3(const float* frame, const bool* mask, int r, int c, float fallback) {
    if (r < 0 || r >= kRows || c < 0 || c >= kCols) return fallback;
    float best = -std::numeric_limits<float>::infinity();
    for (int dr = -1; dr <= 1; ++dr) {
        const int nr = r + dr;
        if (nr < 0 || nr >= kRows) continue;
        for (int dc = -1; dc <= 1; ++dc) {
            const int nc = c + dc;
            if (nc < 0 || nc >= kCols) continue;
            const int idx = nr * kCols + nc;
            if (mask && mask[idx]) continue;
            if (std::isfinite(frame[idx]) && frame[idx] > best) best = frame[idx];
        }
    }
    return std::isfinite(best) ? best : fallback;
}

// O(1) 9x9 (81-pixel) point-source check around (pr, pc) for far-mounted / grazing-angle
// burners (<= 8 px half-maximum footprint and >= 10 C contrast above the 9x9 perimeter).
// Rejects broad diffuse warmers (sun patches, dishwasher plumes, human bodies).
bool isCompactPointSource(const float* frame, const bool* mask, int pr, int pc, float pmax, float ambient_c) {
    if (!frame || pr < 0 || pr >= kRows || pc < 0 || pc >= kCols) return false;
    if (!std::isfinite(pmax) || !std::isfinite(ambient_c) || (pmax - ambient_c) < 13.0f) return false;
    const float half_c = ambient_c + 0.5f * (pmax - ambient_c);
    int fwhm_px = 0;
    float ring4[32];
    int rn = 0;
    for (int dr = -4; dr <= 4; ++dr) {
        const int nr = pr + dr;
        if (nr < 0 || nr >= kRows) continue;
        for (int dc = -4; dc <= 4; ++dc) {
            const int nc = pc + dc;
            if (nc < 0 || nc >= kCols) continue;
            const int idx = nr * kCols + nc;
            if (mask && mask[idx]) continue;
            const float v = frame[idx];
            if (!std::isfinite(v)) continue;
            if (v >= half_c) {
                if (++fwhm_px > 8) return false;
            }
            if (std::max(std::abs(dr), std::abs(dc)) == 4) {
                ring4[rn++] = v;
            }
        }
    }
    if (fwhm_px < 1 || rn < 4) return false;
    std::nth_element(ring4, ring4 + rn / 2, ring4 + rn);
    return (pmax - ring4[rn / 2]) >= 10.0f;
}

}  // namespace

void HotSpotTracker::update(const float* frame, const bool* mask, bool single_only, bool input_changed,
                            float primary_temp, int primary_row, int primary_col, float ambient_c, double now) {
    single_only_ = single_only;
    const bool check_compact = (!single_only && global_init_ && !global_obs_.isRunning() &&
                                primary_temp >= static_cast<float>(cfg_.compact_onset_floor_c - 0.5) &&
                                primary_temp < static_cast<float>(cfg_.hot_threshold));
    const bool compact_spot = check_compact &&
                              isCompactPointSource(frame, mask, primary_row, primary_col, primary_temp, ambient_c);

    // Unsegmented fail-safe observer over primary_temp: guarantees that flickering
    // rings or shifting peaks never lose total cooktop timeout tracking when not cooling.
    if (!global_init_) {
        global_obs_.initState(primary_temp, now, ambient_c);
        global_init_ = true;
    } else {
        if (input_changed) global_obs_.rebase(primary_temp, now);
        global_obs_.update(primary_temp, now, ambient_c, compact_spot);
    }

    if (single_only) {
        if (!initialized_) {
            obs_[0].initState(primary_temp, now, ambient_c);
            initialized_ = true;
        } else {
            if (input_changed) obs_[0].rebase(primary_temp, now);
            obs_[0].update(primary_temp, now, ambient_c);
        }
        active_[0] = true;
        init_[0] = true;
        r_[0] = primary_row;
        c_[0] = primary_col;
        if (spawn_time_[0] <= 0.0) spawn_time_[0] = now;
        for (int k = 1; k < kMaxHotSpots; ++k) {
            if (active_[k] || init_[k] || obs_[k].isRunning()) {
                obs_[k].initState(ambient_c, now, ambient_c);
            }
            active_[k] = false;
            init_[k] = false;
            r_[k] = -1;
            c_[k] = -1;
            spawn_time_[k] = 0.0;
        }
        return;
    }

    if (!initialized_) {
        obs_[0].initState(primary_temp, now, ambient_c);
        active_[0] = (primary_temp >= cfg_.hot_threshold);
        init_[0] = true;
        r_[0] = active_[0] ? primary_row : -1;
        c_[0] = active_[0] ? primary_col : -1;
        spawn_time_[0] = active_[0] ? now : 0.0;
        for (int k = 1; k < kMaxHotSpots; ++k) {
            obs_[k].initState(ambient_c, now, ambient_c);
            active_[k] = false;
            init_[k] = false;
            r_[k] = -1;
            c_[k] = -1;
            spawn_time_[k] = 0.0;
        }
        initialized_ = true;
        return;
    }

    const float floor_c = static_cast<float>(cfg_.hot_threshold) - 15.0f;
    const HotPeak primary_pk{primary_temp, primary_row, primary_col};
    HotPeak peaks[kMaxHotSpots];
    const HotPeak* forced = (primary_row >= 0 && primary_row < kRows &&
                             primary_col >= 0 && primary_col < kCols) ? &primary_pk : nullptr;
    const int np = (primary_temp > floor_c)
                       ? findPeaks(frame, mask, floor_c, 5, 3.0f, peaks, kMaxHotSpots, forced)
                       : 0;

    // Pass 1: greedily match live hot tracks within 5 px (d2 <= 25) so a cold/dying
    // track cannot steal a peak from an actively hot burner.
    // Pass 1b: match wide-pan rim peak shifts (d2 <= 100) when the track's pixel lies
    // inside that unmatched peak's own downhill watershed basin.
    // Pass 2: reconnect recovering cold/occluded tracks within 3 px (d2 <= 9).
    int match_pk[kMaxHotSpots];
    int pk_owner[kMaxHotSpots];
    for (int k = 0; k < kMaxHotSpots; ++k) {
        match_pk[k] = -1;
        pk_owner[k] = -1;
    }
    bool pk_used[kMaxHotSpots] = {};
    auto matchStage = [&](bool hot_stage, int max_d2_excl, bool require_same_basin) {
        for (int pass = 0; pass < kMaxHotSpots; ++pass) {
            int best_k = -1, best_p = -1;
            float best_score = 1e9f;
            for (int k = 0; k < kMaxHotSpots; ++k) {
                if (!active_[k] || match_pk[k] >= 0 || r_[k] < 0 || c_[k] < 0) continue;
                const bool is_hot = obs_[k].temp >= obs_[k].cfg.hot_threshold;
                if (is_hot != hot_stage) continue;
                const int b = (r_[k] < kRows && c_[k] < kCols) ? basin_[r_[k] * kCols + c_[k]] : -1;
                for (int p = 0; p < np; ++p) {
                    if (pk_used[p]) continue;
                    if (require_same_basin && b != p) continue;
                    const int dr = peaks[p].row - r_[k];
                    const int dc = peaks[p].col - c_[k];
                    const int d2 = dr * dr + dc * dc;
                    if (d2 >= max_d2_excl) continue;
                    // Never let an active hot track jump > 2 px onto a sub-threshold cold remnant peak.
                    if (hot_stage && d2 > 4 && peaks[p].temp < static_cast<float>(obs_[k].cfg.hot_threshold - 2.0)) {
                        continue;
                    }
                    const float dtemp = std::fabs(peaks[p].temp - static_cast<float>(obs_[k].temp));
                    const float score = static_cast<float>(d2) + 0.5f * dtemp;
                    if (score < best_score) {
                        best_score = score;
                        best_k = k;
                        best_p = p;
                    }
                }
            }
            if (best_k < 0) break;
            match_pk[best_k] = best_p;
            pk_owner[best_p] = best_k;
            pk_used[best_p] = true;
        }
    };
    matchStage(true, 26, false);
    matchStage(true, 101, true);
    matchStage(false, 10, false);

    // Spawn free track slots for any newly hot unmatched peak.
    double pending_donor_peak[kMaxHotSpots] = {};
    bool pending_donor_cooling[kMaxHotSpots] = {};
    bool existing_hazard = false;
    for (int m = 0; m < kMaxHotSpots; ++m) {
        if (active_[m] && init_[m] && (obs_[m].isExpired() || obs_[m].active_heat)) {
            existing_hazard = true;
        }
    }
    for (int p = 0; p < np; ++p) {
        if (pk_used[p]) continue;
        for (int k = 0; k < kMaxHotSpots; ++k) {
            if (!active_[k]) {
                const double hot_c = obs_[k].cfg.hot_threshold;
                if (peaks[p].temp >= hot_c) {
                    if (!existing_hazard) {
                        for (int m = 0; m < kMaxHotSpots; ++m) {
                            if (!active_[m] || !init_[m]) continue;
                            const bool m_dropping = obs_[m].cooling ||
                                                    (obs_[m].peak_c - obs_[m].smooth_c) >= 3.0 ||
                                                    (obs_[m].peak_c - obs_[m].temp) >= 5.0;
                            if (m_dropping && obs_[m].peak_c >= static_cast<double>(peaks[p].temp) + 15.0) {
                                if (obs_[m].peak_c > pending_donor_peak[k]) {
                                    pending_donor_peak[k] = obs_[m].peak_c;
                                }
                                if (obs_[m].cooling) pending_donor_cooling[k] = true;
                            }
                        }
                    }
                    match_pk[k] = p;
                    pk_owner[p] = k;
                    pk_used[p] = true;
                    active_[k] = true;
                    init_[k] = false;
                    r_[k] = peaks[p].row;
                    c_[k] = peaks[p].col;
                    spawn_time_[k] = now;
                }
                break;
            }
        }
    }

    // Deduplicate unmatched tracks whose pixel merged into another active peak's
    // downhill watershed basin or 5 px min_dist exclusion disc (prevents stacked zombie tracks).
    for (int k = 0; k < kMaxHotSpots; ++k) {
        if (!active_[k] || match_pk[k] >= 0 || r_[k] < 0 || c_[k] < 0) continue;
        int merged_p = (r_[k] < kRows && c_[k] < kCols) ? basin_[r_[k] * kCols + c_[k]] : -1;
        if (merged_p < 0) {
            int best_d2 = 25;
            for (int p = 0; p < np; ++p) {
                const int dr = peaks[p].row - r_[k];
                const int dc = peaks[p].col - c_[k];
                const int d2 = dr * dr + dc * dc;
                if (d2 < best_d2) {
                    best_d2 = d2;
                    merged_p = p;
                }
            }
        }
        if (merged_p >= 0 && merged_p < np && pk_owner[merged_p] >= 0 && pk_owner[merged_p] != k) {
            const int dst = pk_owner[merged_p];
            if (spawn_time_[k] > 0.0 && (spawn_time_[dst] <= 0.0 || spawn_time_[k] < spawn_time_[dst])) {
                spawn_time_[dst] = spawn_time_[k];
            }
            if (init_[k] && init_[dst]) {
                if (obs_[k].isExpired()) obs_[dst].latched = true;
                if (obs_[k].cooling && !obs_[dst].cooling && (now - spawn_time_[dst] < 60.0 || obs_[dst].elapsed(now) < 60.0)) {
                    const double dst_hot = obs_[dst].cfg.hot_threshold;
                    obs_[dst] = obs_[k];
                    obs_[dst].cfg.hot_threshold = dst_hot;
                } else if (!obs_[k].cooling && !obs_[dst].cooling &&
                           obs_[k].isRunning() && obs_[dst].isRunning() &&
                           obs_[k].elapsed(now) > obs_[dst].elapsed(now)) {
                    obs_[dst].timer_start = obs_[k].timer_start;
                    obs_[dst].carried_s = obs_[k].carried_s;
                }
            } else if (init_[k] && !init_[dst] && obs_[k].cooling) {
                const double dst_hot = obs_[dst].cfg.hot_threshold;
                obs_[dst] = obs_[k];
                obs_[dst].cfg.hot_threshold = dst_hot;
                init_[dst] = true;
            }
            obs_[k].initState(ambient_c, now, ambient_c);
            active_[k] = false;
            init_[k] = false;
            r_[k] = -1;
            c_[k] = -1;
            spawn_time_[k] = 0.0;
        }
    }

    bool any_active = false;
    for (int k = 0; k < kMaxHotSpots; ++k) {
        if (!active_[k]) continue;
        const int p = match_pk[k];
        const float val = (p >= 0) ? peaks[p].temp : localUnmaskedMax3x3(frame, mask, r_[k], c_[k], ambient_c);
        if (p >= 0) {
            r_[k] = peaks[p].row;
            c_[k] = peaks[p].col;
        }
        if (!init_[k]) {
            obs_[k].initState(val, now, ambient_c);
            if (input_changed) obs_[k].rebase(val, now);
            obs_[k].update(val, now, ambient_c);
            if (pending_donor_peak[k] > 0.0 && !input_changed) {
                obs_[k].beginRelocEquilibration(val, pending_donor_peak[k], now, pending_donor_cooling[k]);
            }
            init_[k] = true;
        } else {
            if (input_changed) obs_[k].rebase(val, now);
            obs_[k].update(val, now, ambient_c);
        }
        if (!obs_[k].isRunning()) {
            active_[k] = false;
            init_[k] = false;
            r_[k] = -1;
            c_[k] = -1;
            spawn_time_[k] = 0.0;
        } else {
            any_active = true;
        }
    }

    if (any_active) {
        bool any_track_cooling = false;
        bool any_track_hazard = false;
        for (int k = 0; k < kMaxHotSpots; ++k) {
            if (!active_[k]) continue;
            if (obs_[k].cooling) any_track_cooling = true;
            if (obs_[k].isExpired() || obs_[k].active_heat) any_track_hazard = true;
        }
        for (int k = 0; k < kMaxHotSpots; ++k) {
            if (!active_[k] || !obs_[k].reloc_eq_active) continue;
            if (any_track_hazard) obs_[k].cancelRelocEquilibration();
            else if (any_track_cooling) obs_[k].confirmRelocDonor();
        }
    }

    // When zero tracks are active (stove idle below floor), keep track 0
    // current on primary_temp so idle diagnostics/rebase stay seamless.
    if (!any_active) {
        if (input_changed) obs_[0].rebase(primary_temp, now);
        obs_[0].update(primary_temp, now, ambient_c, compact_spot);
        init_[0] = true;
    }
}

namespace {

int trackerPhaseRank(Phase p) {
    switch (p) {
        case Phase::Alarm: return 3;
        case Phase::Watching: return 2;
        case Phase::Cooling: return 1;
        default: return 0;
    }
}

}  // namespace

HotSpotSummary HotSpotTracker::summarize(double now, float ambient_c) const {
    HotSpotSummary out{};
    out.winning_index = -1;
    out.cool_eta_s = -1.0f;

    if (single_only_) {
        out.telemetry = global_obs_.telemetry(now);
        out.phase = out.telemetry.phase;
        out.temp_c = static_cast<float>(global_obs_.temp);
        out.active_tracks = active_[0] ? 1 : 0;
        out.any_running = global_obs_.isRunning();
        out.any_expired = global_obs_.isExpired();
        if (out.phase == Phase::Cooling) {
            out.cool_eta_s = static_cast<float>(computeCoolEtaS(
                global_obs_.temp, ambient_c, global_obs_.cfg.hot_threshold, out.telemetry.tau_est_s));
        }
        return out;
    }

    bool any_cooling = false;
    int active_count = 0;
    for (int k = 0; k < kMaxHotSpots; ++k) {
        if (!active_[k]) continue;
        ++active_count;
        if (obs_[k].isRunning()) out.any_running = true;
        if (obs_[k].isExpired()) out.any_expired = true;
        if (obs_[k].phase() == Phase::Cooling) any_cooling = true;
    }
    out.any_running = out.any_running || global_obs_.isRunning();
    out.active_tracks = active_count;

    const double rls_warmup_s = (cfg_.min_obs_weight > 0.0 && cfg_.min_obs_weight < 1.0)
                                    ? (-cfg_.window_s * std::log(1.0 - cfg_.min_obs_weight) + 2.0 * cfg_.smooth_tc_s)
                                    : 10.5;
    const double newborn_debounce_s = std::min(std::max(10.5, rls_warmup_s), 0.5 * cfg_.duration);
    int win = -1;
    int win_rank = -1;
    ObserverTelemetry win_tel{};
    double win_rem = 1e18;
    double win_cool_eta = -1.0;
    double win_cool_temp = -1e9;

    bool all_tracks_protected = (active_count > 0) && !out.any_expired;
    for (int k = 0; k < kMaxHotSpots; ++k) {
        if (!active_[k]) continue;
        const ObserverTelemetry tel = obs_[k].telemetry(now);
        int r = trackerPhaseRank(tel.phase);
        // Anti-flicker debounce: while another burner is visibly cooling,
        // wait out the EW-RLS warmup window (-window_s * ln(1 - min_obs_weight) + 2 * smooth_tc_s)
        // before a newly spawned non-climbing secondary spot overrides Cooling -> Watching,
        // hold across bounded passive lid/wall equilibration of a pot moved off a cooling burner,
        // and never let a sub-threshold dying track override Cooling (zero delay to Alarm).
        const double track_age_s = (spawn_time_[k] > 0.0 && now >= spawn_time_[k])
                                       ? (now - spawn_time_[k])
                                       : tel.elapsed_s;
        const bool actively_climbing = (cfg_.max_heat_tau_s > 0.0) &&
                                       (obs_[k].s0 >= cfg_.min_obs_weight) &&
                                       (tel.rate_per_s >= (1.0 / cfg_.max_heat_tau_s));
        const bool reloc_holding = obs_[k].isRelocEquilibrating(now) &&
                                   obs_[k].reloc_donor_confirmed &&
                                   !actively_climbing;
        if (tel.phase != Phase::Cooling && !reloc_holding) {
            all_tracks_protected = false;
        }
        if (any_cooling && tel.phase == Phase::Watching && !actively_climbing &&
            (track_age_s < newborn_debounce_s || reloc_holding || obs_[k].temp < obs_[k].cfg.hot_threshold)) {
            r = 0;
        }
        const double eta = (tel.phase == Phase::Cooling)
                               ? computeCoolEtaS(obs_[k].temp, ambient_c, obs_[k].cfg.hot_threshold, tel.tau_est_s)
                               : -1.0;

        bool better = (win < 0) || (r > win_rank);
        if (!better && r == win_rank) {
            if (r == 2 || r == 3) {
                const double rem = (tel.remaining_s >= 0.0) ? tel.remaining_s : 1e18;
                better = (rem < win_rem);
            } else if (r == 1) {
                if (eta >= 0.0 && (win_cool_eta < 0.0 || eta > win_cool_eta)) {
                    better = true;
                } else if (eta < 0.0 && win_cool_eta < 0.0 && obs_[k].temp > win_cool_temp) {
                    better = true;
                }
            }
        }
        if (better) {
            win = k;
            win_rank = r;
            win_tel = tel;
            win_rem = (tel.remaining_s >= 0.0) ? tel.remaining_s : 1e18;
            if (tel.phase == Phase::Cooling) {
                win_cool_eta = eta;
                win_cool_temp = obs_[k].temp;
            }
        }
    }

    // Fail-safe backstop: unless all active segmented pots are stably cooling
    // (or in bounded post-move lid equilibration from a confirmed cooling donor),
    // allow the unsegmented global observer over primary_temp to compete so a
    // wide flickering gas ring or hopping hotspot can never reset the deadline.
    if (!all_tracks_protected && global_obs_.isExpired()) out.any_expired = true;
    const bool tracks_all_cooling = all_tracks_protected &&
                                    ((win_tel.phase == Phase::Cooling) || !any_cooling) &&
                                    !out.any_expired;
    if (!tracks_all_cooling) {
        const ObserverTelemetry gtel = global_obs_.telemetry(now);
        const int gr = trackerPhaseRank(gtel.phase);
        const double grem = (gtel.remaining_s >= 0.0) ? gtel.remaining_s : 1e18;
        bool use_global = (win < 0) || (gr > win_rank);
        if (!use_global && gr == win_rank && (gr == 2 || gr == 3)) {
            use_global = (grem < win_rem);
        }
        if (use_global) {
            win = -1;
            win_tel = gtel;
            if (gtel.phase == Phase::Cooling) {
                win_cool_eta = computeCoolEtaS(global_obs_.temp, ambient_c, global_obs_.cfg.hot_threshold, gtel.tau_est_s);
            }
        }
    }

    out.winning_index = win;
    out.telemetry = win_tel;
    out.phase = win_tel.phase;
    out.temp_c = static_cast<float>((win < 0) ? global_obs_.temp : obs_[win].temp);
    out.cool_eta_s = (win_tel.phase == Phase::Cooling) ? static_cast<float>(win_cool_eta) : -1.0f;
    return out;
}

const ThermalObserver& HotSpotTracker::winningObserver(double now, float ambient_c) const {
    const HotSpotSummary s = summarize(now, ambient_c);
    return (s.winning_index < 0) ? global_obs_ : obs_[s.winning_index];
}

ObserverCarryState HotSpotTracker::winningCarryState(double now, float ambient_c) const {
    return winningObserver(now, ambient_c).carryState();
}

bool HotSpotTracker::anyRunning() const {
    if (global_obs_.isRunning()) return true;
    for (int k = 0; k < kMaxHotSpots; ++k) {
        if ((active_[k] || k == 0) && obs_[k].isRunning()) return true;
    }
    return false;
}

double HotSpotTracker::winningRemaining(double now, float ambient_c) const {
    return winningObserver(now, ambient_c).timerRemaining(now);
}

bool MaskGuard::update(const float* frame, const bool* mask, double now, float* out_temp, int* out_row,
                       int* out_col) {
    float masked_hot = -std::numeric_limits<float>::infinity();
    if (mask) {
        for (int i = 0; i < kPixels; ++i)
            if (mask[i] && frame[i] > masked_hot) masked_hot = frame[i];
    }
    if (masked_hot >= kMaskLimitC) {
        engaged_ = true;
        cool_since_ = -1;
    } else if (engaged_) {
        if (masked_hot >= kMaskReleaseC) {
            cool_since_ = -1;
        } else if (cool_since_ < 0) {
            cool_since_ = now;
        } else if (now - cool_since_ >= kMaskReleaseS) {
            engaged_ = false;
            cool_since_ = -1;
        }
    }
    return maskedMax(frame, engaged_ ? nullptr : mask, out_temp, out_row, out_col);
}

bool AlarmInput::update(const float* frame, const bool* mask, double now, float* out_temp, int* out_row,
                        int* out_col) {
    const bool ok = guard_.update(frame, mask, now, out_temp, out_row, out_col);
    bool ignored[kPixels];  // on the stack: no heap on the alarm path
    for (int i = 0; i < kPixels; ++i) ignored[i] = !guard_.engaged() && mask && mask[i];
    changed_ = false;
    if (have_ignored_ && !std::equal(ignored, ignored + kPixels, ignored_)) {
        // Only a switch that moves the reading matters: what would the
        // previous frame's pixels read now?
        float before;
        int r, c;
        const bool had = maskedMax(frame, ignored_, &before, &r, &c);
        changed_ = ok && (!had || before != *out_temp);
    }
    std::copy(ignored, ignored + kPixels, ignored_);
    have_ignored_ = true;
    return ok;
}

float frameMedian(const float* frame) {
    float scratch[kPixels];  // on the stack: no heap on the alarm path
    std::copy(frame, frame + kPixels, scratch);
    std::nth_element(scratch, scratch + kPixels / 2, scratch + kPixels);
    return scratch[kPixels / 2];
}

}  // namespace sd
