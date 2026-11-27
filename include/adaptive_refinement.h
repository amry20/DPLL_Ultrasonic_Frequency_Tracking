#pragma once
#include <cmath>
#include <cstdint>
#include "peak_stage_analysis.h"

// One bounded operation. Peak mode samples 7, 9 or 11 ordered frequencies per
// stage, then refines a bracket around a smoothed, locally fitted maximum.
class AdaptiveRefinement {
public:
    bool begin(float low, float high, float resolution, uint8_t mode, uint16_t budget, uint8_t samplesPerStage = 0) {
        if (!std::isfinite(low) || !std::isfinite(high) || !std::isfinite(resolution) ||
            low < 1000 || high > 100000 || high <= low || resolution < 0.5f ||
            mode > 1 || budget < 3) return false;
        if (samplesPerStage == 0) samplesPerStage = budget == 21 || budget == 27 || budget == 33 ? budget / 3 : 9;
        if (mode == 0 && samplesPerStage != 7 && samplesPerStage != 9 && samplesPerStage != 11) return false;
        if (mode == 0 && budget < samplesPerStage + 2) return false;
        lo = low; hi = high; tolerance = resolution; phase = mode == 1;
        limit = budget; count = 0; state = 0; failed = false;
        stagePoints = phase ? 7 : samplesPerStage;
        gridIndex = 0; gridStep = (hi - lo) / (stagePoints - 1);
        anchorFrequency = 0.5f * (low + high);
        acquisition = 0; stageNumber = 1; stopReason = 1;
        deltaCurrentPct = deltaPhaseDeg = noiseAmp = 0;
        selectedFrequency = NAN; qualityGood = phase;
        next = phase ? lo : anchorFrequency;
        return true;
    }
    // Returns true only when another point is necessary and budget permits it.
    bool observe(float value, bool valid, float measuredPhaseDeg = 0) {
        ++count;
        if (!valid || !std::isfinite(value) || !std::isfinite(measuredPhaseDeg)) { failed = true; stopReason = 4; return false; }
        if (phase) {
            if (std::fabs(value) > 180) { failed = true; return false; }
            if (state == 0) { y1 = value; state = 1; next = hi; return count < limit; }
            if (state == 1) {
                y2 = value;
                if (std::fabs(y2 - y1) > 180 || (y1 > 0 && y2 < 0)) { failed = true; return false; }
                if (y1 > 0 && y2 > 0) return expand(true);
                if (y1 < 0 && y2 < 0) return expand(false);
                state = 2;
                if (y1 == 0 || y2 == 0) { hi = lo; return false; }
            } else {
                if (value == 0) { lo = hi = next; return false; }
                if (value < 0) { lo = next; y1 = value; }
                else { hi = next; y2 = value; }
            }
            next = 0.5f * (lo + hi);
        } else {
            if (acquisition == 0) {
                refCurrent = value; refPhase = measuredPhaseDeg;
                acquisition = 1; next = lo; return count < limit;
            }
            if (acquisition == 1) {
                values[gridIndex] = value; phases[gridIndex] = measuredPhaseDeg;
                if (++gridIndex < stagePoints) next = lo + gridStep * gridIndex;
                else { acquisition = 2; next = anchorFrequency; }
                return count < limit;
            }
            if (refCurrent <= 0 || value <= 0) { failed = true; stopReason = 4; return false; }
            deltaCurrentPct = (value / refCurrent - 1) * 100;
            deltaPhaseDeg = wrap(measuredPhaseDeg - refPhase);
            float normalized[11];
            for (int i = 0; i < stagePoints; ++i) {
                const float fraction = float(i + 1) / (stagePoints + 1);
                normalized[i] = values[i] * refCurrent / (refCurrent + fraction * (value - refCurrent));
            }
            const PeakStageAnalysis analysis = analysePeakStage(normalized, stagePoints);
            const float* filtered = analysis.smooth;
            noiseAmp = analysis.noise;
            const int best = analysis.best;
            selectedFrequency = best > 0 && best < stagePoints - 1 ? lo + gridStep * best : NAN;
            const float phaseSlope = std::fabs(wrap(phases[stagePoints-1] - phases[0]) / (hi - lo));
            if (std::fabs(deltaCurrentPct) > std::fmax(1.0f, 300 * noiseAmp / refCurrent) ||
                std::fabs(deltaPhaseDeg) > std::fmax(0.5f, phaseSlope * tolerance)) {
                qualityGood = false; stopReason = 6; return false;
            }
            if (!analysis.significant) { qualityGood = false; stopReason = 5; return false; }
            qualityGood = true;
            if (best == 0 || best == stagePoints - 1) return expand(best == 0);
            const float curvature = filtered[best-1] - 2 * filtered[best] + filtered[best+1];
            float offset = curvature < 0 ? 0.5f * (filtered[best-1] - filtered[best+1]) / curvature : 0;
            offset = std::fmax(-0.5f, std::fmin(0.5f, offset));
            const float center = lo + gridStep * (best + offset);
            lo = std::fmax(1000.0f, center - gridStep);
            hi = std::fmin(100000.0f, center + gridStep);
            gridStep = (hi - lo) / (stagePoints - 1);
            gridIndex = 0;
            acquisition = 0; ++stageNumber;
            next = anchorFrequency;
        }
        return count < limit && hi - lo > tolerance;
    }
    float nextFrequency() const { return next; }
    bool invalid() const { return failed; }
    float bracketWidth() const { return hi - lo; }
    bool resolved() const { return !failed && qualityGood && stopReason != 5 && stopReason != 6 && hi - lo <= tolerance; }
    uint8_t status() const { return failed ? stopReason == 7 ? 7 : 4 : stopReason != 1 ? stopReason : resolved() ? 2 : count >= limit ? 3 : 1; }
    uint16_t stage() const { return stageNumber; }
    uint8_t role() const { return phase || acquisition == 1 ? 1 : acquisition == 0 ? 2 : 3; }
    float referenceCurrentChangePct() const { return deltaCurrentPct; }
    float referencePhaseChangeDeg() const { return deltaPhaseDeg; }
    float variationAmp() const { return noiseAmp; }
    float candidateFrequency() const { return selectedFrequency; }
private:
    static float wrap(float x) { while (x > 180) x -= 360; while (x < -180) x += 360; return x; }
    bool expand(bool left) {
        const float width = hi - lo;
        const float edge = left ? lo : hi;
        if ((left && lo <= 1000) || (!left && hi >= 100000)) { failed = true; stopReason = 7; return false; }
        lo = std::fmax(1000.0f, edge - width);
        hi = std::fmin(100000.0f, edge + width);
        gridStep = (hi - lo) / (stagePoints - 1);
        gridIndex = 0; state = 0; acquisition = 0; ++stageNumber; next = phase ? lo : anchorFrequency;
        return count < limit;
    }
    float lo = 0, hi = 0, tolerance = 0.5f, y1 = 0, y2 = 0, next = 0;
    float gridStep = 0, values[11] = {};
    float phases[11] = {}, anchorFrequency = 0, refCurrent = 0, refPhase = 0;
    float deltaCurrentPct = 0, deltaPhaseDeg = 0, noiseAmp = 0, selectedFrequency = NAN;
    uint16_t stageNumber = 1;
    uint8_t acquisition = 0, stopReason = 1;
    bool qualityGood = false;
    uint8_t gridIndex = 0;
    uint8_t stagePoints = 7;
    uint8_t state = 0;
    uint16_t count = 0, limit = 65535;
    bool phase = false, failed = false;
};
