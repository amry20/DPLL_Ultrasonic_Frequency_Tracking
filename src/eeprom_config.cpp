/*
 * eeprom_config.cpp
 *
 * Implementation of DPLL configuration persistence in 24LC16B EEPROM.
 */

#include "eeprom_config.h"
#include "eeprom_24lc16b.h"
#include "dpll_controller.h"
#include "dds_ad9833.h"
#include "dac_output.h"
#include "phase_capture.h"
#include "goertzel_capture.h"
#include <string.h>
#include <math.h>

namespace eeprom_config
{
    static uint32_t calcCrc32(const uint8_t *data, size_t len)
    {
        uint32_t crc = 0xFFFFFFFF;
        for (size_t i = 0; i < len; ++i)
        {
            crc ^= data[i];
            for (uint8_t j = 0; j < 8; ++j)
            {
                crc = (crc >> 1) ^ (0xEDB88320 & (-(crc & 1)));
            }
        }
        return ~crc;
    }

    static bool hasValidHeaderAndCrc(const PackedConfig &cfg)
    {
        if (cfg.magic != CONFIG_MAGIC || cfg.version < 1 || cfg.version > CONFIG_VERSION)
        {
            return false;
        }

        // For older records, read the CRC at its original offset.
        const size_t crcLen = (cfg.version >= 9) ? offsetof(PackedConfig, crc32)
                            : (cfg.version >= 7) ? offsetof(PackedConfig, phaseSource)
                            : (cfg.version == 6) ? offsetof(PackedConfig, refResistanceOhms)
                            : (cfg.version == 5) ? offsetof(PackedConfig, burdenCompEnabled)
                            : (cfg.version >= 2) ? offsetof(PackedConfig, rBurdenOhms)
                                                 : 56;
        uint32_t storedCrc;
        if (cfg.length != crcLen + sizeof(storedCrc))
        {
            return false;
        }

        const uint8_t *bytes = reinterpret_cast<const uint8_t *>(&cfg);
        memcpy(&storedCrc, bytes + crcLen, sizeof(storedCrc));
        return storedCrc == calcCrc32(bytes, crcLen) &&
               (cfg.version < 9 || cfg.phaseSource == PHASE_SOURCE_ZCD ||
                cfg.phaseSource == PHASE_SOURCE_GOERTZEL);
    }

    bool saveCurrentConfig(PhaseSource phaseSource)
    {
        if (!eeprom::isConnected())
        {
            return false;
        }

        PackedConfig cfg;
        memset(&cfg, 0, sizeof(cfg));

        cfg.magic                = CONFIG_MAGIC;
        cfg.version              = CONFIG_VERSION;
        cfg.length               = sizeof(PackedConfig);
        cfg.kp                   = dpll::getKp();
        cfg.ki                   = dpll::getKi();
        cfg.kd                   = dpll::getKd();
        cfg.centerVoltage        = dpll::getCenterVoltage();
        cfg.targetPhase          = dpll::getTargetPhase();
        cfg.maxSlew              = dpll::getMaxSlew();
        cfg.loopPeriodMs         = dpll::getLoopPeriodMs();
        cfg.lockThresholdNs      = dpll::getLockThresholdNs();
        cfg.lockHoldCycles       = dpll::getLockHoldCycles();
        cfg.lockMemoryTimeoutMs  = dpll::getLockMemoryTimeoutMs();
        cfg.streamPeriodMs       = dpll::getStreamPeriodMs();
        cfg.signalLossBehavior   = (uint8_t)dpll::getSignalLossBehavior();
        cfg.generatorSource      = (uint8_t)dpll::getGeneratorSource();
        cfg.ddsMcoClock          = (uint8_t)dds::getMcoClock();
        cfg.captureRefEdge       = (uint8_t)phase_capture::getRefEdge();
        cfg.captureZcdEdge       = (uint8_t)phase_capture::getZcdEdge();
        cfg.trackingDirection    = (uint8_t)dpll::getTrackingDirection();
        cfg.ddsCenterFreq        = dpll::getDdsCenterFreq();
        cfg.ddsMinFreq           = dpll::getDdsMinFreq();
        cfg.ddsMaxFreq           = dpll::getDdsMaxFreq();
        cfg.ddsMaxSlew           = dpll::getDdsMaxSlew();

        goertzel_capture::BurdenModel bm = goertzel_capture::getBurdenModel();
        cfg.rBurdenOhms          = bm.rBurdenOhms;
        cfg.cBurdenFarads        = bm.cBurdenFarads;
        cfg.lSecHenries          = bm.lSecHenries;
        cfg.ctTurnsRatio         = bm.ctTurnsRatio;
        cfg.frontEndAtten        = bm.frontEndAtten;
        cfg.phaseOffsetDeg       = bm.phaseOffsetDeg;
        cfg.burdenCompEnabled    = bm.burdenCompEnabled ? 1 : 0;
        cfg.refResistanceOhms = bm.refResistanceOhms;
        cfg.refCapacitanceFarads = bm.refCapacitanceFarads;
        cfg.refCompEnabled = bm.refCompEnabled ? 1 : 0;
        cfg.phaseSource = static_cast<uint8_t>(phaseSource);

        // Calculate CRC32 over all fields except the crc32 field itself
        size_t crcLen = offsetof(PackedConfig, crc32);
        cfg.crc32 = calcCrc32(reinterpret_cast<const uint8_t *>(&cfg), crcLen);

        if (!eeprom::writeBuffer(EEPROM_CONFIG_ADDR, reinterpret_cast<const uint8_t *>(&cfg), sizeof(cfg)))
        {
            return false;
        }

        // Verify write by reading back
        PackedConfig verify;
        if (!eeprom::readBuffer(EEPROM_CONFIG_ADDR, reinterpret_cast<uint8_t *>(&verify), sizeof(verify)))
        {
            return false;
        }

        return (memcmp(&cfg, &verify, sizeof(cfg)) == 0);
    }

    bool loadSavedConfig(PhaseSource &phaseSource)
    {
        if (!eeprom::isConnected())
        {
            return false;
        }

        PackedConfig cfg;
        if (!eeprom::readBuffer(EEPROM_CONFIG_ADDR, reinterpret_cast<uint8_t *>(&cfg), sizeof(cfg)))
        {
            return false;
        }

        if (!hasValidHeaderAndCrc(cfg))
        {
            return false;
        }

        // Sanity checks on loaded values
        if (!isfinite(cfg.kp) || !isfinite(cfg.ki) || !isfinite(cfg.kd) ||
            !isfinite(cfg.targetPhase) ||
            !isfinite(cfg.centerVoltage) || cfg.centerVoltage < 0.0f || cfg.centerVoltage > 3.3f ||
            cfg.loopPeriodMs < 1 || cfg.loopPeriodMs > 1000 ||
            (cfg.version >= 2 && cfg.generatorSource == 0))
        {
            return false;
        }

        // Apply DDS & generator parameters first if version >= 2
        if (cfg.version >= 2)
        {
            if (cfg.generatorSource <= 2)
            {
                dpll::setGeneratorSource((dpll::GeneratorSource)cfg.generatorSource);
            }
            if (cfg.generatorSource == 1 || cfg.generatorSource == 2)
            {
                // Auto-heal legacy EEPROM configs where resetConfig()/setup() accidentally saved DAC gains/slew into PWM Dither mode
                if (cfg.ddsMaxSlew <= 100.0f)
                {
                    cfg.ddsMaxSlew = 20000.0f;
                }
                if (cfg.kp > 0.0f && cfg.kp <= 0.00001f && cfg.ki > 0.0f && cfg.ki <= 0.001f)
                {
                    cfg.kp = 0.01f;
                    cfg.ki = 0.1f;
                }
            }
            dpll::setDdsFreqLimits(cfg.ddsMinFreq, cfg.ddsMaxFreq);
            dpll::setDdsMaxSlew(cfg.ddsMaxSlew);
            dpll::setDdsCenterFreq(cfg.ddsCenterFreq);
            if (cfg.ddsMcoClock < (uint8_t)dds::MCO_CLOCK_COUNT)
            {
                dds::setMcoClock((dds::McoClockSelection)cfg.ddsMcoClock);
            }
        }

        // Apply capture edge polarities if version >= 3
        if (cfg.version >= 3)
        {
            if (cfg.captureRefEdge <= 2)
            {
                phase_capture::setRefEdge((phase_capture::EdgePolarity)cfg.captureRefEdge);
            }
            if (cfg.captureZcdEdge <= 2)
            {
                phase_capture::setZcdEdge((phase_capture::EdgePolarity)cfg.captureZcdEdge);
            }
        }
        else
        {
            phase_capture::setRefEdge(phase_capture::CAPTURE_RISING);
            phase_capture::setZcdEdge(phase_capture::CAPTURE_RISING);
        }

        // Apply tracking direction if version >= 4
        if (cfg.version >= 4)
        {
            if (cfg.trackingDirection <= 1)
            {
                dpll::setTrackingDirection((dpll::TrackingDirection)cfg.trackingDirection);
            }
        }
        else
        {
            dpll::setTrackingDirection(dpll::TRACKING_DIR_NORMAL);
        }

        dpll::begin(cfg.centerVoltage, cfg.kp, cfg.ki, cfg.kd);
        dpll::setTargetPhase(cfg.targetPhase);
        if (cfg.version >= 2 && (cfg.generatorSource == 1 || cfg.generatorSource == 2))
        {
            dpll::setDdsMaxSlew(cfg.ddsMaxSlew);
        }
        else
        {
            dpll::setMaxSlew(cfg.maxSlew);
        }
        dpll::setLoopPeriodMs(cfg.loopPeriodMs);
        dpll::setLockThresholdNs(cfg.lockThresholdNs);
        dpll::setLockHoldCycles(cfg.lockHoldCycles);
        dpll::setLockMemoryTimeoutMs(cfg.lockMemoryTimeoutMs);
        dpll::setStreamPeriodMs(cfg.streamPeriodMs);
        if (cfg.signalLossBehavior <= 2)
        {
            dpll::setSignalLossBehavior((dpll::SignalLossBehavior)cfg.signalLossBehavior);
        }

        // Ensure DDS output frequency matches the center frequency loaded from EEPROM
        dds::setFrequency((double)dpll::getDdsCenterFreq());

        // Apply Goertzel CT burden model if version >= 5
        goertzel_capture::setReferenceModel(1000.0f, 1e-9f, true);
        if (cfg.version >= 7) goertzel_capture::setReferenceModel(
            cfg.refResistanceOhms, cfg.refCapacitanceFarads,
            cfg.version == 7 ? true : cfg.refCompEnabled != 0);
        if (cfg.version >= 5)
        {
            const bool compEn = (cfg.version >= 6) ? (cfg.burdenCompEnabled != 0) : false;
            goertzel_capture::setBurdenModel(
                cfg.rBurdenOhms,
                cfg.cBurdenFarads,
                cfg.lSecHenries,
                cfg.ctTurnsRatio,
                cfg.frontEndAtten,
                cfg.phaseOffsetDeg,
                compEn);
        }
        else
        {
            goertzel_capture::resetBurdenModel();
        }

        phaseSource = cfg.version >= 9 ? static_cast<PhaseSource>(cfg.phaseSource)
                                       : kDefaultPhaseSource;
        return true;
    }

    bool hasValidConfig()
    {
        if (!eeprom::isConnected())
        {
            return false;
        }

        PackedConfig cfg;
        if (!eeprom::readBuffer(EEPROM_CONFIG_ADDR, reinterpret_cast<uint8_t *>(&cfg), sizeof(cfg)))
        {
            return false;
        }

        return hasValidHeaderAndCrc(cfg);
    }

    bool eraseConfig()
    {
        if (!eeprom::isConnected())
        {
            return false;
        }

        // Fill entire PackedConfig area with 0xFF (factory unprogrammed state)
        return eeprom::fill(EEPROM_CONFIG_ADDR, 0xFF, sizeof(PackedConfig));
    }

    bool resetConfig()
    {
        bool ok = eraseConfig();

        // Restore factory baseline configuration to DPLL controller & hardware peripherals
        // Restore the PA8 PWM generator and frequency control baseline.
        dpll::setGeneratorSource(dpll::GENERATOR_SOURCE_PWM_DITHER);
        dpll::setDdsFreqLimits(20000.0f, 40000.0f);
        dpll::setDdsMaxSlew(20000.0f);
        dpll::setDdsCenterFreq(28000.0f);
        dds::setMcoClock(dds::MCO_CLOCK_HSE_8MHZ);

        dpll::begin(1.65f, 0.01f, 0.1f, 0.0f);
        dpll::setTargetPhase(600.0f);
        dpll::setLoopPeriodMs(20);
        dpll::setLockThresholdNs(500.0f);
        dpll::setLockHoldCycles(2);
        dpll::setLockMemoryTimeoutMs(5000);
        dpll::setStreamPeriodMs(10);
        dpll::setSignalLossBehavior(dpll::SIGNAL_LOSS_FREEZE);

        dac::setVoltage(1.65f);
        dds::setFrequency(28000.0);
        phase_capture::setRefEdge(phase_capture::CAPTURE_RISING);
        phase_capture::setZcdEdge(phase_capture::CAPTURE_RISING);
        dpll::setTrackingDirection(dpll::TRACKING_DIR_NORMAL);
        goertzel_capture::resetBurdenModel();

        return ok;
    }

} // namespace eeprom_config
