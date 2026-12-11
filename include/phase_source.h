#pragma once

#include <stdint.h>

// Values shared by the USB protocol and the EEPROM record.
enum PhaseSource : uint8_t {
    PHASE_SOURCE_ZCD = 0,     // TIM2 input capture on PA0 / PA1
    PHASE_SOURCE_GOERTZEL = 1 // Dual ADC on PC4 / PA7
};

constexpr PhaseSource kDefaultPhaseSource = PHASE_SOURCE_GOERTZEL;
