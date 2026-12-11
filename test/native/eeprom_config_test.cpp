#include "eeprom_config.h"
#include "eeprom_24lc16b.h"
#include "dpll_controller.h"
#include "dds_ad9833.h"
#include "dac_output.h"
#include "phase_capture.h"
#include "goertzel_capture.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

#define CHECK(expr) do { if (!(expr)) { \
    std::fprintf(stderr, "%s:%d: %s failed\n", __FILE__, __LINE__, #expr); \
    std::abort(); \
} } while (false)

namespace {
uint8_t storage[eeprom::CAPACITY_BYTES];
float targetPhase = 625.0f;
constexpr size_t v8CrcOffset = 108;
constexpr size_t v9CrcOffset = offsetof(eeprom_config::PackedConfig, crc32);
static_assert(offsetof(eeprom_config::PackedConfig, phaseSource) == v8CrcOffset);
static_assert(v9CrcOffset == v8CrcOffset + 1);

void writeFixtureCrc(size_t offset)
{
    uint32_t crc = 0xFFFFFFFF;
    for (size_t i = 0; i < offset; ++i) {
        crc ^= storage[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
        }
    }
    crc ^= 0xFFFFFFFF;
    std::memcpy(storage + offset, &crc, sizeof(crc));
}
}

namespace eeprom {
bool isConnected() { return true; }
bool writeBuffer(uint16_t addr, const uint8_t *src, size_t len)
{
    std::memcpy(storage + addr, src, len);
    return true;
}
bool readBuffer(uint16_t addr, uint8_t *dest, size_t len)
{
    std::memcpy(dest, storage + addr, len);
    return true;
}
bool fill(uint16_t addr, uint8_t value, size_t len)
{
    std::memset(storage + addr, value, len);
    return true;
}
}

namespace dpll {
float getKp() { return 0.01f; }
float getKi() { return 0.1f; }
float getKd() { return 0.0f; }
float getCenterVoltage() { return 1.65f; }
float getTargetPhase() { return targetPhase; }
float getMaxSlew() { return 20000.0f; }
uint32_t getLoopPeriodMs() { return 20; }
float getLockThresholdNs() { return 500.0f; }
uint32_t getLockHoldCycles() { return 2; }
uint32_t getLockMemoryTimeoutMs() { return 5000; }
uint32_t getStreamPeriodMs() { return 10; }
SignalLossBehavior getSignalLossBehavior() { return SIGNAL_LOSS_FREEZE; }
GeneratorSource getGeneratorSource() { return GENERATOR_SOURCE_PWM_DITHER; }
TrackingDirection getTrackingDirection() { return TRACKING_DIR_NORMAL; }
float getDdsCenterFreq() { return 28000.0f; }
float getDdsMinFreq() { return 20000.0f; }
float getDdsMaxFreq() { return 40000.0f; }
float getDdsMaxSlew() { return 20000.0f; }
void begin(float, float, float, float) {}
void setTargetPhase(float value) { targetPhase = value; }
void setMaxSlew(float) {}
void setLoopPeriodMs(uint32_t) {}
void setLockThresholdNs(float) {}
void setLockHoldCycles(uint32_t) {}
void setLockMemoryTimeoutMs(uint32_t) {}
void setStreamPeriodMs(uint32_t) {}
void setSignalLossBehavior(SignalLossBehavior) {}
void setGeneratorSource(GeneratorSource) {}
void setTrackingDirection(TrackingDirection) {}
void setDdsCenterFreq(float) {}
void setDdsFreqLimits(float, float) {}
void setDdsMaxSlew(float) {}
}

namespace dds {
McoClockSelection getMcoClock() { return MCO_CLOCK_HSE_8MHZ; }
bool setMcoClock(McoClockSelection) { return true; }
void setFrequency(double) {}
}
namespace dac { void setVoltage(float) {} }
namespace phase_capture {
EdgePolarity getRefEdge() { return CAPTURE_RISING; }
EdgePolarity getZcdEdge() { return CAPTURE_RISING; }
void setRefEdge(EdgePolarity) {}
void setZcdEdge(EdgePolarity) {}
}
namespace goertzel_capture {
BurdenModel getBurdenModel() { return {}; }
void setBurdenModel(float, float, float, float, float, float, bool) {}
void setReferenceModel(float, float, bool) {}
void resetBurdenModel() {}
}

int main()
{
    using namespace eeprom_config;
    CHECK(saveCurrentConfig(PHASE_SOURCE_ZCD));
    CHECK(hasValidConfig());
    PhaseSource source = kDefaultPhaseSource;
    targetPhase = 0.0f;
    CHECK(loadSavedConfig(source) && source == PHASE_SOURCE_ZCD);
    CHECK(targetPhase == 625.0f);

    CHECK(saveCurrentConfig(PHASE_SOURCE_GOERTZEL));
    CHECK(loadSavedConfig(source) && source == PHASE_SOURCE_GOERTZEL);

    // The phase byte is covered by v9's CRC.
    storage[v8CrcOffset] = PHASE_SOURCE_ZCD;
    CHECK(!hasValidConfig());
    CHECK(!loadSavedConfig(source) && source == PHASE_SOURCE_GOERTZEL);

    storage[v8CrcOffset] = 2;
    writeFixtureCrc(v9CrcOffset);
    CHECK(!hasValidConfig());
    CHECK(!loadSavedConfig(source) && source == PHASE_SOURCE_GOERTZEL);

    // Build the original v8 record: its CRC starts where v9 adds the source byte.
    const uint16_t legacyVersion = 8;
    const uint16_t legacyLength = v8CrcOffset + sizeof(uint32_t);
    std::memcpy(storage + offsetof(PackedConfig, version), &legacyVersion, sizeof(legacyVersion));
    std::memcpy(storage + offsetof(PackedConfig, length), &legacyLength, sizeof(legacyLength));
    writeFixtureCrc(v8CrcOffset);
    source = PHASE_SOURCE_ZCD;
    targetPhase = 0.0f;
    CHECK(hasValidConfig());
    CHECK(loadSavedConfig(source) && source == kDefaultPhaseSource);
    CHECK(targetPhase == 625.0f);

    CHECK(saveCurrentConfig(PHASE_SOURCE_ZCD));
    const float invalidTarget = std::numeric_limits<float>::quiet_NaN();
    std::memcpy(storage + offsetof(PackedConfig, targetPhase), &invalidTarget, sizeof(invalidTarget));
    writeFixtureCrc(v9CrcOffset);
    CHECK(!loadSavedConfig(source) && source == kDefaultPhaseSource);
    CHECK(targetPhase == 625.0f);

    CHECK(eraseConfig() && !hasValidConfig());
    std::puts("PASS: EEPROM phase source round-trip, validation and v8 compatibility");
}
