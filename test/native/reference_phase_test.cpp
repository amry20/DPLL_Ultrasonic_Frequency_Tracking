#undef NDEBUG
#include <cassert>
#include <cmath>
#include "reference_phase.h"
int main() {
    constexpr float pi = 3.14159265358979323846f;
    assert(referencePhaseCorrectionRad(33580, 1000, 1e-9f, false) == 0);
    assert(referencePhaseCorrectionRad(33580, 1000, 0, true) == 0);
    const float correction = referencePhaseCorrectionRad(33580, 1000, 1e-9f, true);
    assert(std::fabs(correction * 180 / pi - 11.91368f) < 0.01f);
    // A synthetic in-phase sinus current with a delayed reference produces
    // -atan(wRC) measured lag. Calibration must restore zero, not double lag.
    const double lag = std::atan(2 * 3.141592653589793 * 33580 * 1e-6);
    const float measured = static_cast<float>(-lag);
    assert(std::fabs(measured + correction) < 1e-6f);
    assert(referencePhaseCorrectionRad(100000, 1000, 1e-9f, true) > correction);
}
