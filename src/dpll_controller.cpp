/*
 * dpll_controller.cpp
 *
 * Implementation of the DPLL PI controller supporting dual generator sources:
 *   1. GENERATOR_SOURCE_DAC : Controls VCO (CD4046) voltage via DAC1 (PA4)
 *   2. GENERATOR_SOURCE_DDS : Modulates frequency directly on AD9833 DDS via SPI1
 */

#include "dpll_controller.h"
#include "dac_output.h"
#include "dds_ad9833.h"
#include "dma_dithering_sqw.h"
#include "phase_capture.h"
#include "output_interlock.h"
#include <cmath>

namespace dpll {

namespace {

// Every generator frequency write goes through here so the capture layer can tell a commanded
// frequency step apart from a real pulse-end jump.
inline void setPwmFreq(float f)
{
  dma_sqw::setFrequency(f);
  phase_capture::notifyFrequencyCommand();
}

GeneratorSource s_generatorSource = GENERATOR_SOURCE_PWM_DITHER;
TrackingDirection s_trackingDirection = TRACKING_DIR_NORMAL;

// DAC mode PID gains (V/ns, V/ns/s)
float s_dacKp = 0.000002f;
float s_dacKi = 0.0002f;
float s_dacKd = 0.0f;

// DDS mode PID gains (Hz/ns, Hz/ns/s)
// Tuned for stable tracking without high-frequency phase hunting:
// 0.01 Hz/ns corresponds to 10 Hz per 1000 ns (~11.8° at 32 kHz).
float s_ddsKp = 0.01f;
float s_ddsKi = 0.1f;
float s_ddsKd = 0.0f;

float s_centerVoltage = 1.65f;
float s_targetPhaseNs = 600.0f;

float s_lastError = 0.0f;
bool  s_haveLastError = false;

// DAC limits & output
float s_minVoltage = 0.0f;
float s_maxVoltage = 3.3f;
float s_outputVoltage = 1.65f;
float s_maxSlew = 30.0f; // V/s

// DDS frequency limits & output
float s_ddsCenterFreq = 28000.0f; // Hz
float s_ddsMinFreq    = 20000.0f; // Hz
float s_ddsMaxFreq    = 40000.0f; // Hz
float s_ddsMaxSlew    = 20000.0f; // Hz/s
float s_outputFreq    = 28000.0f; // Hz

float s_integral = 0.0f;
bool s_enabled = true;

// --- Loop / acquisition config (configurable via opcode) ---
uint32_t s_loopPeriodMs      = 20;
float    s_lockThresholdNs   = 500.0f;
bool     s_manualMode        = false;
float    s_lockedCenterV     = 1.65f;
bool     s_haveLockedCenter  = false;
uint32_t s_lockHoldCycles    = 2;
uint32_t s_streamPeriodMs    = 10;   // monitor stream rate (ms); 10 ms = 100 Hz fixed

SignalLossBehavior s_signalLossBehavior = SIGNAL_LOSS_FREEZE;

// Lock memory timeout
uint32_t s_lockMemoryTimeoutMs = 5000; // 0 = never expire
uint32_t s_signalAbsentSince   = 0;    // millis() when signal first went absent
bool     s_signalWasAbsent     = false;
bool     s_freezeTimedOut      = false;

// At the minimum 1 ms control interval, this spans the 20 ms tail guard.
constexpr uint8_t kTrackingHistorySize = 32;
constexpr uint32_t kTrackingTailGuardMs = 20;
struct FrequencyCheckpoint {
  uint32_t ms;
  float outputHz;
  float integralHz;
};
FrequencyCheckpoint s_trackingHistory[kTrackingHistorySize];
uint8_t s_trackingHistoryHead = 0;
uint8_t s_trackingHistoryCount = 0;
FrequencyCheckpoint s_resumeTracking{};
bool s_haveResumeTracking = false;

void clearTrackingHistory()
{
  s_trackingHistoryHead = s_trackingHistoryCount = 0;
}

bool validCheckpoint(const FrequencyCheckpoint &point)
{
  return point.outputHz >= s_ddsMinFreq && point.outputHz <= s_ddsMaxFreq &&
         point.integralHz >= s_ddsMinFreq && point.integralHz <= s_ddsMaxFreq;
}

void applyTrackingFrequency(float hz)
{
  if (s_generatorSource == GENERATOR_SOURCE_PWM_DITHER) setPwmFreq(hz);
  else dds::setFrequency(static_cast<double>(hz));
}

} // namespace

bool isFrequencyGenerator()
{
  return (s_generatorSource == GENERATOR_SOURCE_DDS || s_generatorSource == GENERATOR_SOURCE_PWM_DITHER);
}

void begin(float centerVoltage, float kp, float ki, float kd)
{
  invalidateTrackingMemory();
  s_centerVoltage = centerVoltage;
  setGains(kp, ki);
  setKd(kd);
  s_integral = 0.0f;
  s_outputVoltage = centerVoltage;
  s_outputFreq = s_ddsCenterFreq;
  s_haveLastError = false;
  s_enabled = !output_interlock::isShutdown();

  if (s_generatorSource == GENERATOR_SOURCE_PWM_DITHER) {
    dac::setVoltage(1.65f); // park DAC
    dma_sqw::begin(s_outputFreq);
    dma_sqw::enableOutput(s_enabled);
  } else if (s_generatorSource == GENERATOR_SOURCE_DDS) {
    dac::setVoltage(1.65f); // park DAC
    dds::setFrequency((double)s_outputFreq);
    dds::enableOutput(s_enabled);
  } else {
    dac::setVoltage(s_outputVoltage);
    // Keep DDS alive at configured frequency for scope testing / dual monitoring
    dds::setFrequency((double)s_outputFreq);
    dds::enableOutput(s_enabled);
  }
}

GeneratorSource getGeneratorSource()
{
  return s_generatorSource;
}

void setGeneratorSource(GeneratorSource src)
{
  // PA8 PWM is the only wired reference generator.
  if (src != GENERATOR_SOURCE_PWM_DITHER) {
    src = GENERATOR_SOURCE_PWM_DITHER;
  }

  if (src == s_generatorSource) {
    return;
  }

  // Stop previous generator if needed
  if (s_generatorSource == GENERATOR_SOURCE_PWM_DITHER) {
    dma_sqw::stop();
  }

  s_generatorSource = src;
  s_integral = 0.0f;
  s_haveLastError = false;

  if (s_generatorSource == GENERATOR_SOURCE_PWM_DITHER) {
    dac::setVoltage(1.65f);
    dds::enableOutput(false); // Mute DDS
    s_outputFreq = s_ddsCenterFreq;
    dma_sqw::begin(s_outputFreq);
    dma_sqw::enableOutput(s_enabled);
  } else if (s_generatorSource == GENERATOR_SOURCE_DDS) {
    dac::setVoltage(1.65f);
    dds::setMcoClock(dds::getMcoClock()); // Reconfigure PA8 back to MCO1
    s_outputFreq = s_ddsCenterFreq;
    dds::setFrequency((double)s_outputFreq);
    dds::enableOutput(s_enabled);
  } else {
    // Restore DAC to center voltage
    s_outputVoltage = s_centerVoltage;
    dac::setVoltage(s_outputVoltage);
    // Keep DDS running at center frequency
    s_outputFreq = s_ddsCenterFreq;
    dds::setFrequency((double)s_outputFreq);
  }
}

TrackingDirection getTrackingDirection()
{
  return s_trackingDirection;
}

void setTrackingDirection(TrackingDirection dir)
{
  if (dir != s_trackingDirection) invalidateTrackingMemory();
  s_trackingDirection = dir;
}

float getDdsCenterFreq()
{
  return s_ddsCenterFreq;
}

void setDdsCenterFreq(float freqHz)
{
  if (dma_sqw::isSupportedFrequency(freqHz)) {
    invalidateTrackingMemory();
    s_ddsCenterFreq = freqHz;
    s_outputFreq = s_ddsCenterFreq;
    s_haveLastError = false;
    if (s_generatorSource == GENERATOR_SOURCE_PWM_DITHER) {
      setPwmFreq(s_outputFreq);
    } else {
      dds::setFrequency((double)s_outputFreq);
    }
  }
}

float getDdsMinFreq()
{
  return s_ddsMinFreq;
}

float getDdsMaxFreq()
{
  return s_ddsMaxFreq;
}

void setDdsFreqLimits(float minHz, float maxHz)
{
  if (dma_sqw::isSupportedFrequency(minHz) && maxHz > minHz && dma_sqw::isSupportedFrequency(maxHz)) {
    if (minHz != s_ddsMinFreq || maxHz != s_ddsMaxFreq) invalidateTrackingMemory();
    s_ddsMinFreq = minHz;
    s_ddsMaxFreq = maxHz;
    if (s_outputFreq < s_ddsMinFreq) s_outputFreq = s_ddsMinFreq;
    if (s_outputFreq > s_ddsMaxFreq) s_outputFreq = s_ddsMaxFreq;
    if (s_generatorSource == GENERATOR_SOURCE_PWM_DITHER) {
      float currF = dma_sqw::getFrequency();
      if (currF > 0.0f && (currF < s_ddsMinFreq || currF > s_ddsMaxFreq)) {
        setPwmFreq(s_outputFreq);
      }
    }
  }
}

float getDdsMaxSlew()
{
  return s_ddsMaxSlew;
}

void setDdsMaxSlew(float hzPerSecond)
{
  if (hzPerSecond > 0.0f) {
    s_ddsMaxSlew = hzPerSecond;
  }
}

float lastFrequency()
{
  if (s_generatorSource == GENERATOR_SOURCE_PWM_DITHER) {
    return dma_sqw::getFrequency();
  } else if (s_generatorSource == GENERATOR_SOURCE_DDS) {
    return static_cast<float>(dds::getFrequency());
  }
  return s_outputFreq;
}

void setTargetPhase(float targetNs)
{
  if (!std::isfinite(targetNs) || targetNs == s_targetPhaseNs) return;
  invalidateTrackingMemory();
  s_targetPhaseNs = targetNs;
}

void setCenterVoltage(float centerV)
{
  if (centerV >= 0.0f && centerV <= 3.3f) {
    s_centerVoltage = centerV;
    if (!isFrequencyGenerator()) {
      s_outputVoltage = centerV;
      s_haveLastError = false;
      dac::setVoltage(s_outputVoltage);
    }
  }
}

void setGains(float kp, float ki)
{
  if (!std::isfinite(kp) || !std::isfinite(ki)) return;
  if (isFrequencyGenerator()) {
    s_ddsKp = kp;
    s_ddsKi = ki;
  } else {
    s_dacKp = kp;
    s_dacKi = ki;
  }
}

void setKd(float kd)
{
  if (!std::isfinite(kd)) return;
  if (isFrequencyGenerator()) {
    s_ddsKd = kd;
  } else {
    s_dacKd = kd;
  }
}

void setOutputLimits(float minV, float maxV)
{
  s_minVoltage = minV;
  s_maxVoltage = maxV;
}

void setMaxSlew(float ratePerSecond)
{
  if (ratePerSecond <= 0.0f) {
    ratePerSecond = isFrequencyGenerator() ? 20000.0f : 30.0f;
  }
  if (isFrequencyGenerator()) {
    s_ddsMaxSlew = ratePerSecond;
  } else {
    s_maxSlew = ratePerSecond;
  }
}

void enable(bool on)
{
  if (on && output_interlock::isShutdown()) return;
  if (on && !s_enabled) {
    if (isFrequencyGenerator()) {
      s_integral = s_outputFreq - s_ddsCenterFreq;
      if (s_generatorSource == GENERATOR_SOURCE_PWM_DITHER) {
        dma_sqw::enableOutput(true);
      } else {
        dds::enableOutput(true);
      }
    } else {
      s_integral = s_outputVoltage - s_centerVoltage;
    }
    s_haveLastError = false;
  }
  if (on) {
    s_manualMode = false;
  }
  s_enabled = on;
}

bool isEnabled()
{
  return s_enabled;
}

void reset()
{
  invalidateTrackingMemory();
  s_manualMode = false;
  s_outputVoltage = s_centerVoltage;
  s_outputFreq = s_ddsCenterFreq;
  s_haveLastError = false;

  if (s_generatorSource == GENERATOR_SOURCE_PWM_DITHER) {
    setPwmFreq(s_outputFreq);
  } else if (s_generatorSource == GENERATOR_SOURCE_DDS) {
    dds::setFrequency((double)s_outputFreq);
  } else {
    dac::setVoltage(s_outputVoltage);
  }
}

void restartAtVoltage(float startingVoltage)
{
  if (s_manualMode || output_interlock::isShutdown()) return;
  if (startingVoltage < s_minVoltage) startingVoltage = s_minVoltage;
  if (startingVoltage > s_maxVoltage) startingVoltage = s_maxVoltage;
  s_outputVoltage = startingVoltage;
  s_haveLastError = false;
  s_enabled = true;
  if (s_generatorSource == GENERATOR_SOURCE_DAC) {
    dac::setVoltage(s_outputVoltage);
  }
}

void restartAtFrequency(float startingFreq)
{
  if (s_manualMode || output_interlock::isShutdown()) return;
  if (startingFreq < s_ddsMinFreq) startingFreq = s_ddsMinFreq;
  if (startingFreq > s_ddsMaxFreq) startingFreq = s_ddsMaxFreq;
  s_outputFreq = startingFreq;
  s_haveLastError = false;
  s_enabled = true;
  if (s_generatorSource == GENERATOR_SOURCE_PWM_DITHER) {
    dma_sqw::enableOutput(true);
    setPwmFreq(s_outputFreq);
  } else if (s_generatorSource == GENERATOR_SOURCE_DDS) {
    dds::enableOutput(true);
    dds::setFrequency((double)s_outputFreq);
  }
}

void invalidateTrackingMemory()
{
  clearTrackingHistory();
  s_haveResumeTracking = false;
  clearLockedCenter();
}

void recordFrequencyTracking(uint32_t nowMs)
{
  if (!s_enabled || s_manualMode || output_interlock::isShutdown() ||
      !isFrequencyGenerator() || s_signalLossBehavior != SIGNAL_LOSS_FREEZE) return;
  const FrequencyCheckpoint point{nowMs, lastFrequency(), s_outputFreq};
  if (!validCheckpoint(point)) return;
  s_trackingHistory[s_trackingHistoryHead] = point;
  s_trackingHistoryHead = (s_trackingHistoryHead + 1U) % kTrackingHistorySize;
  if (s_trackingHistoryCount < kTrackingHistorySize) ++s_trackingHistoryCount;
}

bool parkFrequencyTracking()
{
  if (!isFrequencyGenerator() || s_manualMode || output_interlock::isShutdown() ||
      s_signalLossBehavior != SIGNAL_LOSS_FREEZE || s_freezeTimedOut) return false;

  // At signal loss, ignore the tail relative to the last trusted update, not
  // to the delayed signal-loss detection. A short/noisy pulse cannot replace
  // the checkpoint with its final sample.
  const unsigned newest = (s_trackingHistoryHead + kTrackingHistorySize - 1U) % kTrackingHistorySize;
  for (unsigned age = 1; age < s_trackingHistoryCount; ++age) {
    const unsigned idx = (newest + kTrackingHistorySize - age) % kTrackingHistorySize;
    const auto &point = s_trackingHistory[idx];
    if (s_trackingHistory[newest].ms - point.ms >= kTrackingTailGuardMs) {
      s_resumeTracking = point;
      s_haveResumeTracking = true;
      break;
    }
  }
  clearTrackingHistory();
  if (!s_haveResumeTracking || !validCheckpoint(s_resumeTracking)) return false;
  applyTrackingFrequency(s_resumeTracking.outputHz);
  return true;
}

bool resumeFrequencyTracking()
{
  if (!isFrequencyGenerator() || s_manualMode || output_interlock::isShutdown() ||
      s_signalLossBehavior != SIGNAL_LOSS_FREEZE || s_freezeTimedOut ||
      !s_haveResumeTracking || !validCheckpoint(s_resumeTracking)) return false;

  // The commanded frequency already contains P; do not use it as the
  // integrator seed, or P would accumulate again on every pulse.
  s_outputFreq = s_resumeTracking.integralHz;
  s_haveLastError = false; // Do not differentiate across the gap.
  applyTrackingFrequency(s_resumeTracking.outputHz);
  enable(true);
  return true;
}

float update(float phaseErrorNs, float dtSeconds)
{
  if (!s_enabled || output_interlock::isShutdown() ||
      !std::isfinite(phaseErrorNs) || !std::isfinite(dtSeconds)) {
    return isFrequencyGenerator() ? s_outputFreq : s_outputVoltage;
  }

  // Sanitize dt (avoid huge steps on first call / overflow)
  if (dtSeconds <= 0.0f) {
    dtSeconds = 1e-6f;
  }
  if (dtSeconds > 1.0f) {
    dtSeconds = 1.0f; // Cap at 1 s to avoid integral windup spikes
  }

  // Error in nanoseconds (target - measured)
  float error = s_targetPhaseNs - phaseErrorNs;
  if (s_trackingDirection == TRACKING_DIR_INVERTED) {
    error = -error;
  }

  // Integral Deadband: When phase error is very close to target (<= 30 ns), freeze
  // integral accumulation to prevent hunting/creep. Full integral action is active
  // whenever phase is outside 30 ns so it quickly pulls phase right to the target!
  float intError = error;
  if (fabsf(error) <= 30.0f) {
    intError = 0.0f;
  }

  if (isFrequencyGenerator())
  {
    // --- Direct Frequency Tracking (PID with Slew & Bounds Anti-Windup) ---
    float deltaProp = s_ddsKp * error;
    float deltaInt  = s_ddsKi * intError * dtSeconds;

    float derivative = 0.0f;
    if (s_haveLastError) {
      derivative = s_ddsKd * (error - s_lastError) / dtSeconds;
    }
    s_lastError = error;
    s_haveLastError = true;

    float lastF = (s_generatorSource == GENERATOR_SOURCE_PWM_DITHER)
                    ? dma_sqw::getFrequency()
                    : static_cast<float>(dds::getFrequency());
    if (lastF <= 0.0f) lastF = s_outputFreq;

    // Effective output bounds for this step combine [minFreq, maxFreq] and max slew rate
    float maxStep = s_ddsMaxSlew * dtSeconds;
    float stepMaxFreq = s_ddsMaxFreq;
    float stepMinFreq = s_ddsMinFreq;
    if (lastF + maxStep < stepMaxFreq) stepMaxFreq = lastF + maxStep;
    if (lastF - maxStep > stepMinFreq) stepMinFreq = lastF - maxStep;
    if (stepMaxFreq < s_ddsMinFreq) stepMaxFreq = s_ddsMinFreq;
    if (stepMinFreq > s_ddsMaxFreq) stepMinFreq = s_ddsMaxFreq;

    // Candidate integral update bounded within [minFreq, maxFreq]
    float nextIntegralFreq = s_outputFreq + deltaInt;
    if (nextIntegralFreq > s_ddsMaxFreq) nextIntegralFreq = s_ddsMaxFreq;
    if (nextIntegralFreq < s_ddsMinFreq) nextIntegralFreq = s_ddsMinFreq;

    float pdTerm = deltaProp + derivative;
    float targetFreq = nextIntegralFreq + pdTerm;

    // Clamp output to effective step bounds with directional anti-windup
    // (never push s_outputFreq backwards when deltaProp is large, and never wind up past slew limit)
    if (targetFreq > stepMaxFreq) {
      targetFreq = stepMaxFreq;
      if (deltaInt > 0.0f) {
        float maxAllowedInt = stepMaxFreq - pdTerm;
        if (maxAllowedInt < s_outputFreq) maxAllowedInt = s_outputFreq;
        if (nextIntegralFreq > maxAllowedInt) nextIntegralFreq = maxAllowedInt;
      }
    } else if (targetFreq < stepMinFreq) {
      targetFreq = stepMinFreq;
      if (deltaInt < 0.0f) {
        float minAllowedInt = stepMinFreq - pdTerm;
        if (minAllowedInt > s_outputFreq) minAllowedInt = s_outputFreq;
        if (nextIntegralFreq < minAllowedInt) nextIntegralFreq = minAllowedInt;
      }
    }

    if (nextIntegralFreq > s_ddsMaxFreq) nextIntegralFreq = s_ddsMaxFreq;
    if (nextIntegralFreq < s_ddsMinFreq) nextIntegralFreq = s_ddsMinFreq;
    s_outputFreq = nextIntegralFreq;

    if (s_generatorSource == GENERATOR_SOURCE_PWM_DITHER) {
      setPwmFreq(targetFreq);
    } else {
      dds::setFrequency((double)targetFreq);
    }
    return targetFreq;
  }
  else
  {
    // --- External VCO DAC Voltage Tracking (Continuous Incremental Form: V_new = V_curr ± ΔV) ---
    float deltaProp = s_dacKp * error;
    float deltaInt  = s_dacKi * intError * dtSeconds;

    float derivative = 0.0f;
    if (s_haveLastError) {
      derivative = s_dacKd * (error - s_lastError) / dtSeconds;
    }
    s_lastError = error;
    s_haveLastError = true;

    s_outputVoltage += deltaInt;
    float targetV = s_outputVoltage + deltaProp + derivative;

    // Anti-stall guard (DAC mode):
    // When DAC drops below resonance (< center - 0.12 V) and the transducer slips
    // into the capacitive dead zone (phase >> target, e.g. > target + 800 ns),
    // the system experiences phase slope reversal (dPhase/dDAC < 0).
    // The negative error would normally drive the DAC into the bottom rail.
    // Detect this condition and steer voltage back up towards center to re-acquire resonance.
    if ((phaseErrorNs > (s_targetPhaseNs + 800.0f)) &&
        (s_outputVoltage < (s_centerVoltage - 0.12f))) {
      const float recoveryStep = s_maxSlew * 0.5f * dtSeconds;
      s_outputVoltage += recoveryStep;
      if (s_outputVoltage > s_centerVoltage) {
        s_outputVoltage = s_centerVoltage;
      }
      targetV = s_outputVoltage;
      s_haveLastError = false;
    }

    // Clamp output with anti-windup
    if (targetV > s_maxVoltage) {
      targetV = s_maxVoltage;
      s_outputVoltage = s_maxVoltage - deltaProp;
    } else if (targetV < s_minVoltage) {
      targetV = s_minVoltage;
      s_outputVoltage = s_minVoltage - deltaProp;
    }

    // Voltage slew-rate limit
    float maxStep = s_maxSlew * dtSeconds;
    float lastV = dac::lastRaw() * (3.3f / 4095.0f);
    if (targetV - lastV > maxStep) {
      targetV = lastV + maxStep;
    } else if (lastV - targetV > maxStep) {
      targetV = lastV - maxStep;
    }

    dac::setVoltage(targetV);
    return targetV;
  }
}

float lastVoltage()
{
  return (s_generatorSource == GENERATOR_SOURCE_DAC) ? (dac::lastRaw() * (3.3f / 4095.0f)) : s_outputVoltage;
}

void shutdown()
{
  s_enabled = false;
  s_integral = 0.0f;
  if (s_generatorSource == GENERATOR_SOURCE_PWM_DITHER) {
    dma_sqw::enableOutput(false);
  } else if (s_generatorSource == GENERATOR_SOURCE_DDS) {
    dds::enableOutput(false);
  } else {
    s_outputVoltage = s_minVoltage;
    dac::setVoltage(s_outputVoltage);
  }
}

void manualSet(float voltage)
{
  // No DAC-controlled generator is wired. Preserve the active PA8 output.
  (void)voltage;
}

void manualSetFreq(float freqHz)
{
  if (output_interlock::isShutdown() || !dma_sqw::isSupportedFrequency(freqHz)) return;
  setManualMode(true);
  s_enabled = false;
  s_integral = 0.0f;
  setGeneratorSource(GENERATOR_SOURCE_PWM_DITHER);
  s_outputFreq = freqHz;
  dac::setVoltage(1.65f); // Park DAC safely at 1.65 V neutral
  if (s_generatorSource == GENERATOR_SOURCE_PWM_DITHER) {
    setPwmFreq(s_outputFreq);
    dma_sqw::enableOutput(true);
  } else {
    dds::enableOutput(true);
    dds::setFrequency((double)s_outputFreq);
  }
}

float getKp()            { return isFrequencyGenerator() ? s_ddsKp : s_dacKp; }
float getKi()            { return isFrequencyGenerator() ? s_ddsKi : s_dacKi; }
float getKd()            { return isFrequencyGenerator() ? s_ddsKd : s_dacKd; }
float getCenterVoltage() { return s_centerVoltage; }
float getTargetPhase()   { return s_targetPhaseNs; }
float getMaxSlew()       { return isFrequencyGenerator() ? s_ddsMaxSlew : s_maxSlew; }

// --- Loop / acquisition config ---
uint32_t getLoopPeriodMs()          { return s_loopPeriodMs; }
void     setLoopPeriodMs(uint32_t v){ if (v >= 1 && v <= 1000) s_loopPeriodMs = v; }

float    getLockThresholdNs()       { return s_lockThresholdNs; }
void     setLockThresholdNs(float v){ if (v > 0.0f) s_lockThresholdNs = v; }

bool     getManualMode()            { return s_manualMode; }
void     setManualMode(bool v)      { if (v) invalidateTrackingMemory(); s_manualMode = v; }

float    getLockedCenterV()         { return s_lockedCenterV; }
bool     haveLockedCenter()         { return s_haveLockedCenter; }
void     setLockedCenter(float v)   {
  s_lockedCenterV    = v;
  s_haveLockedCenter = true;
  s_signalWasAbsent  = false;
  s_freezeTimedOut   = false;
}
void     clearLockedCenter()        { s_haveLockedCenter = false; s_lockedCenterV = s_centerVoltage; }

uint32_t getLockHoldCycles()        { return s_lockHoldCycles; }
void     setLockHoldCycles(uint32_t v){ if (v >= 1) s_lockHoldCycles = v; }

uint32_t getStreamPeriodMs()        { return s_streamPeriodMs; }
void     setStreamPeriodMs(uint32_t v){ if (v >= 1) s_streamPeriodMs = v; }

SignalLossBehavior getSignalLossBehavior()                    { return s_signalLossBehavior; }
void               setSignalLossBehavior(SignalLossBehavior b)
{
  if (b != s_signalLossBehavior) invalidateTrackingMemory();
  s_signalLossBehavior = b;
}

uint32_t getLockMemoryTimeoutMs()          { return s_lockMemoryTimeoutMs; }
void     setLockMemoryTimeoutMs(uint32_t ms) { s_lockMemoryTimeoutMs = ms; }

bool     isFreezeTimedOut()                { return s_freezeTimedOut; }

void tickSignalAbsent(uint32_t nowMs)
{
  if (nowMs == 0) {
    s_signalWasAbsent = false;
    s_freezeTimedOut  = false;
    return;
  }
  if (!s_signalWasAbsent) {
    s_signalAbsentSince = nowMs;
    s_signalWasAbsent   = true;
    s_freezeTimedOut    = false;
  }
  if (s_lockMemoryTimeoutMs > 0 && !s_freezeTimedOut) {
    if ((nowMs - s_signalAbsentSince) >= s_lockMemoryTimeoutMs) {
      s_freezeTimedOut   = true;
      s_haveLockedCenter = false;
      s_lockedCenterV    = s_centerVoltage;
      if (s_signalLossBehavior == SIGNAL_LOSS_FREEZE) {
        reset();
      }
    }
  }

  // Handle signal loss behavior
  if (s_signalLossBehavior == SIGNAL_LOSS_CENTER) {
    reset();
  } else if (s_signalLossBehavior == SIGNAL_LOSS_ZERO) {
    shutdown();
  }
  // SIGNAL_LOSS_FREEZE holds last output until s_lockMemoryTimeoutMs expires
}

} // namespace dpll
