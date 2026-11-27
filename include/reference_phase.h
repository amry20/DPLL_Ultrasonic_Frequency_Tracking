#pragma once
#include <cmath>

// ref-minus-current phase must ADD the lag of the first-order REF low-pass.
inline float referencePhaseCorrectionRad(float frequencyHz, float resistanceOhms,
                                         float capacitanceFarads, bool enabled)
{
    return enabled ? std::atan(6.28318530717958647692f * frequencyHz * resistanceOhms * capacitanceFarads) : 0.0f;
}
