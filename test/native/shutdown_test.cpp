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
}
