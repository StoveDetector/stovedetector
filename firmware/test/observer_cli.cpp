// Native C++ driver for ThermalObserver verification suite.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "thermal_observer.h"

int main() {
    sd::ObserverConfig cfg;
    sd::ThermalObserver obs(cfg);
    sd::ObserverCarryState saved{};
    bool has_saved = false;
    double saved_elapsed = 0.0;

    char line[256];
    while (std::fgets(line, sizeof(line), stdin)) {
        char cmd[32];
        double a = 0.0, b = 0.0, c = 0.0;
        const int n = std::sscanf(line, "%31s %lf %lf %lf", cmd, &a, &b, &c);
        if (n < 1) continue;

        if (std::strcmp(cmd, "cfg") == 0 && n >= 3) {
            cfg.hot_threshold = a;
            cfg.duration = b;
            obs = sd::ThermalObserver(cfg);
        } else if (std::strcmp(cmd, "init") == 0 && n >= 3) {
            obs.initState(a, b, n >= 4 ? c : -1e9);
        } else if (std::strcmp(cmd, "upd") == 0 && n >= 3) {
            obs.update(a, b, n >= 4 ? c : -1e9);
            std::printf("%s %.12g %.12g %.12g %.12g %d\n",
                        sd::phaseName(obs.phase()), obs.timerRemaining(b), obs.smooth_c, obs.rate_per_s, obs.s0,
                        obs.active_heat ? 1 : 0);
        } else if (std::strcmp(cmd, "reset") == 0 && n >= 2) {
            obs.resetTimer(a);
        } else if (std::strcmp(cmd, "rebase") == 0 && n >= 3) {
            obs.rebase(a, b);
        } else if (std::strcmp(cmd, "save") == 0 && n >= 2) {
            saved = obs.carryState();
            saved_elapsed = obs.elapsed(a);
            has_saved = true;
        } else if (std::strcmp(cmd, "telem") == 0 && n >= 2) {
            const sd::ObserverTelemetry t = obs.telemetry(a);
            std::printf("telem %s %.12g %.12g %d %.12g %.12g\n",
                        sd::phaseName(t.phase), t.excess_c, std::isinf(t.tau_est_s) ? -1.0 : t.tau_est_s,
                        t.active_heat ? 1 : 0, t.elapsed_s, t.remaining_s);
        } else if (std::strcmp(cmd, "reboot") == 0 && n >= 3) {
            obs = sd::ThermalObserver(cfg);
            obs.initState(a, b);
            obs.update(a, b);
            if (has_saved) obs.restoreElapsed(saved_elapsed, b, &saved);
        }
    }
    return 0;
}
