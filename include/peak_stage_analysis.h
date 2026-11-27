#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

struct PeakStageAnalysis {
    float smooth[11] = {};
    float noise = 0;
    float prominence = 0;
    uint8_t best = 0;
    bool significant = false;
};

// Every location uses five observations and the same quadratic model. At the
// boundaries the fit is one-sided, rather than mixing raw edges and smoothed
// interior values. Residual MAD is a variation estimate, not instrument noise.
inline PeakStageAnalysis analysePeakStage(const float* values, uint8_t n) {
    PeakStageAnalysis out;
    if (!values || n < 5 || n > 11) return out;
    float residual[11], scratch[11];
    for (int i = 0; i < n; ++i) {
        const int first = std::max(0, std::min(int(n) - 5, i - 2));
        float a[3][4] = {};
        for (int j = first; j < first + 5; ++j) {
            const float x = float(j - i), basis[3] = {1, x, x*x};
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) a[r][c] += basis[r] * basis[c];
                a[r][3] += basis[r] * (values[j] - values[i]);
            }
        }
        for (int k = 0; k < 3; ++k) {
            const float divisor = a[k][k];
            for (int c = k; c < 4; ++c) a[k][c] /= divisor;
            for (int r = 0; r < 3; ++r) if (r != k) {
                const float factor = a[r][k];
                for (int c = k; c < 4; ++c) a[r][c] -= factor * a[k][c];
            }
        }
        out.smooth[i] = values[i] + a[0][3];
        residual[i] = values[i] - out.smooth[i]; scratch[i] = residual[i];
        if (out.smooth[i] > out.smooth[out.best]) out.best = i;
    }
    std::sort(scratch, scratch + n);
    const float median = scratch[n/2];
    float mean = 0;
    for (int i = 0; i < n; ++i) { scratch[i] = std::fabs(residual[i] - median); mean += std::fabs(values[i]); }
    std::sort(scratch, scratch + n);
    out.noise = std::max(1.4826f * scratch[n/2], mean / n * 1e-5f);
    if (out.best == 0 || out.best == n-1) {
        const int shoulder = out.best == 0 ? 2 : n-3;
        out.prominence = out.smooth[out.best] - out.smooth[shoulder];
    } else {
        float left = out.smooth[0], right = out.smooth[n-1];
        for (int i = 0; i < out.best; ++i) left = std::min(left, out.smooth[i]);
        for (int i = out.best + 1; i < n; ++i) right = std::min(right, out.smooth[i]);
        out.prominence = out.smooth[out.best] - std::max(left, right);
    }
    out.significant = out.prominence > 3 * out.noise;
    return out;
}
