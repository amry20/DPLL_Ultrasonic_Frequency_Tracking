#include "dac_output.h"
#include "dds_ad9833.h"
#include "dma_dithering_sqw.h"
#include "dpll_controller.h"
#include "output_interlock.h"
#include "phase_capture.h"
#include "sonication_controller.h"
#include <cstdio>
#include <cstdlib>
#include <limits>

#define CHECK(expr) do { if (!(expr)) { \
    std::fprintf(stderr, "%s:%d: %s failed\n", __FILE__, __LINE__, #expr); \
    std::abort(); \
} } while (false)

namespace {
bool pwmEnabled;
float frequency;
}

namespace dma_sqw {
void begin(float hz) { frequency = hz; }
void stop() { pwmEnabled = false; }
void enableOutput(bool on) { pwmEnabled = on; }
void setFrequency(float hz) { frequency = hz; }
float getFrequency() { return frequency; }
}
namespace dac {
void setVoltage(float) {}
uint16_t lastRaw() { return 0; }
}
namespace dds {
void setFrequency(double) {}
double getFrequency() { return 28000.0; }
McoClockSelection getMcoClock() { return MCO_CLOCK_HSE_8MHZ; }
bool setMcoClock(McoClockSelection) { return true; }
void enableOutput(bool) {}
}
namespace phase_capture { void notifyFrequencyCommand() {} }

static void testPulsedTracking()
{
    constexpr float center = 33540.0f;
    dpll::setDdsCenterFreq(center);
    dpll::begin(1.65f, 0.01f, 0.1f);
    dpll::setTargetPhase(600.0f);
    dpll::setLockedCenter(33498.457f);
    dpll::setLockMemoryTimeoutMs(5000);
    float lastParked = center;
    for (uint32_t pulse = 0; pulse < 4; ++pulse) {
        const uint32_t t = 100 + 3400 * pulse;
        if (pulse) {
            CHECK(dpll::resumeFrequencyTracking());
            CHECK(frequency == lastParked);
            dpll::tickSignalAbsent(0);
        }
        for (uint32_t i = 0; i < 20; ++i) {
            // a plant with positive local phase slope: decreasing f reduces error
            const float phaseNs = 600.0f + (frequency - 33420.0f) * 10.0f;
            dpll::update(phaseNs, 0.02f);
            dpll::recordFrequencyTracking(t + i * 20);
        }
        const float trustedTail = frequency;
        // Inject a last update that must not be carried into the next pulse.
        dpll::update(-2000.0f, 0.02f);
        dpll::recordFrequencyTracking(t + 400);
        CHECK(frequency > trustedTail);
        dpll::tickSignalAbsent(t + 410);
        CHECK(dpll::parkFrequencyTracking());
        dpll::enable(false);
        CHECK(frequency == trustedTail && frequency < lastParked);
        lastParked = frequency;
        dpll::tickSignalAbsent(t + 3390);
        CHECK(!dpll::isFreezeTimedOut());
    }
    CHECK(lastParked < dpll::getLockedCenterV());
    dpll::tickSignalAbsent(100 + 3 * 3400 + 410 + 5000);
    CHECK(dpll::isFreezeTimedOut());
    CHECK(!dpll::resumeFrequencyTracking() && frequency == center);
    dpll::tickSignalAbsent(0);

    // With P only, one pulse may move the frequency once; reacquisition
    // must not repeatedly add that same P term to the previous output.
    dpll::begin(1.65f, 0.01f, 0.0f);
    for (uint32_t pulse = 0; pulse < 3; ++pulse) {
        if (pulse) CHECK(dpll::resumeFrequencyTracking());
        for (uint32_t i = 0; i < 3; ++i) {
            dpll::update(1600.0f, 0.02f);
            dpll::recordFrequencyTracking(20000 + pulse * 3400 + i * 20);
        }
        CHECK(dpll::parkFrequencyTracking() && frequency == center - 10.0f);
        dpll::enable(false);
    }
    // A single fresh window after resume is insufficient to replace the park.
    CHECK(dpll::resumeFrequencyTracking());
    dpll::update(2600.0f, 0.02f);
    dpll::recordFrequencyTracking(31000);
    CHECK(dpll::parkFrequencyTracking() && frequency == center - 10.0f);
    dpll::setTargetPhase(700.0f);
    CHECK(!dpll::resumeFrequencyTracking());
    std::puts("PASS: pulsed tracking retains trusted PI progress without accumulating P or saving transients");
}

int main()
{
    dpll::begin(1.65f, 0.01f, 0.1f);
    sonication::begin();
    CHECK(dpll::isEnabled() && pwmEnabled);
    CHECK(sonication::start(50, 100, 1));
    CHECK(sonication::getStatus().state == sonication::STATE_ON);

    output_interlock::latchShutdown();
    sonication::stop();
    dpll::shutdown();
    CHECK(!dpll::isEnabled() && !pwmEnabled);
    CHECK(sonication::getStatus().state == sonication::STATE_IDLE);
    CHECK(GPIOA->BSRR == (1U << 21));
    CHECK(!sonication::start(50, 100, 1));
    CHECK(sonication::getStatus().state == sonication::STATE_IDLE);
    dpll::enable(true);
    dpll::restartAtFrequency(30000.0f);
    dpll::manualSetFreq(30000.0f);
    CHECK(!dpll::isEnabled() && !pwmEnabled && frequency == 28000.0f);
    // EEPROM load calls begin(), and reset/setup paths may attempt to enable the loop.
    dpll::begin(1.65f, 0.01f, 0.1f);
    dpll::reset();
    dpll::enable(true);
    CHECK(!dpll::isEnabled() && !pwmEnabled);

    output_interlock::resume();
    dpll::enable(true);
    CHECK(dpll::isEnabled() && pwmEnabled);
    CHECK(sonication::getStatus().state == sonication::STATE_IDLE);
    CHECK(sonication::start(50, 100, 1));
    sonication::stop();

    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    dpll::setTargetPhase(650.0f);
    dpll::setTargetPhase(nan);
    dpll::setTargetPhase(inf);
    dpll::setGains(inf, 0.2f);
    dpll::setKd(nan);
    CHECK(dpll::getTargetPhase() == 650.0f);
    CHECK(dpll::getKp() == 0.01f && dpll::getKi() == 0.1f && dpll::getKd() == 0.0f);
    dpll::update(nan, 0.02f);
    CHECK(frequency == 28000.0f);
    CHECK(dpll::update(450.0f, 0.02f) > 28000.0f);
    std::puts("PASS: shutdown blocks PWM re-enable and sonication start; non-finite inputs ignored");
    testPulsedTracking();
}
