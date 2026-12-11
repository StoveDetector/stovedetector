#include "flagged_pixels.h"

#include <algorithm>

namespace sd {

bool findFlagged(const uint16_t* words, FlaggedPixels* out) {
    out->n = 0;
    int n = 0;
    uint16_t found[kMaxFlagged];
    for (int i = 0; i < kPixels; ++i) {
        if (words[i] == 0 || (words[i] & 1)) {
            if (n == kMaxFlagged) return false;  // more than a sensor can have: a bad read
            found[n++] = (uint16_t)i;
        }
    }
    for (int i = 0; i < n; ++i) out->idx[i] = found[i];
    out->n = n;
    return true;
}

namespace {
float median4(float a, float b, float c, float d) {
    float v[4] = {a, b, c, d};
    std::sort(v, v + 4);
    return (v[1] + v[2]) / 2.0f;
}
}  // namespace

void correctFlagged(float* to, const FlaggedPixels& f) {
    for (int k = 0; k < f.n; ++k) {
        const int p = f.idx[k], line = p / kCols, col = p % kCols;
        const int last_row = (kRows - 1) * kCols;
        if (line == 0) {
            if (col == 0) to[p] = to[kCols + 1];
            else if (col == kCols - 1) to[p] = to[2 * kCols - 2];
            else to[p] = (to[p + kCols - 1] + to[p + kCols + 1]) / 2.0f;
        } else if (line == kRows - 1) {
            if (col == 0) to[p] = to[last_row - kCols + 1];
            else if (col == kCols - 1) to[p] = to[last_row - 2];
            else to[p] = (to[p - kCols - 1] + to[p - kCols + 1]) / 2.0f;
        } else if (col == 0) {
            to[p] = (to[p - kCols + 1] + to[p + kCols + 1]) / 2.0f;
        } else if (col == kCols - 1) {
            to[p] = (to[p - kCols - 1] + to[p + kCols - 1]) / 2.0f;
        } else {
            to[p] = median4(to[p - kCols - 1], to[p - kCols + 1], to[p + kCols - 1], to[p + kCols + 1]);
        }
    }
}

}  // namespace sd
