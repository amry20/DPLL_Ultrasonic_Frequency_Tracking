#undef NDEBUG
#include <cassert>
#include <cmath>
#include <limits>
#include <initializer_list>
#include "adaptive_refinement.h"
int main() {
    AdaptiveRefinement s;
    assert(!s.begin(33000, 33120, 0.5f, 0, 100, 8));
    assert(!s.begin(33000, 33120, 0.5f, 0, 10, 9));
    for (uint8_t n : {7,9,11}) {
        assert(s.begin(33000, 33120, 0.5f, 0, 200, n));
        int count = 0; bool more;
        do {
            const float f = s.nextFrequency();
            more = s.observe(10000 - (f-33063)*(f-33063), true, 20);
            ++count;
        } while (more);
        assert(count <= 200 && !s.invalid());
        assert(s.status() == 2 || s.status() == 5);
        assert(std::fabs(s.candidateFrequency() - 33063) < 1);
    }
    assert(s.begin(33000, 33120, 0.5f, 0, 200, 9));
    int count = 0; bool more;
    do { ++count; more = s.observe(0.8f, true, 20); } while(more);
    assert(count == 11 && s.status() == 5 && !s.resolved());
    assert(s.begin(33000, 33120, 0.5f, 0, 200, 9)); count = 0;
    do {
        const float f = s.nextFrequency();
        more = s.observe(10000 - (f-33063)*(f-33063), true, s.role() == 3 ? 22 : 20);
        ++count;
    } while(more);
    assert(count == 11 && s.status() == 6 && !s.resolved());
    assert(std::fabs(s.referencePhaseChangeDeg() - 2) < 1e-5f);
    assert(s.begin(33000, 33120, 0.5f, 0, 200, 9)); count = 0;
    do {
        const float f = s.nextFrequency();
        const float gain = s.role() == 3 ? 1.1f : 1;
        more = s.observe((10000 - (f-33063)*(f-33063)) * gain, true, 20);
        ++count;
    } while(more);
    assert(count == 11 && s.status() == 6 && !s.resolved());
    assert(std::fabs(s.referenceCurrentChangePct() - 10) < 1e-3f);
    assert(s.begin(33000, 33010, 0.5f, 0, 230, 9)); count = 0;
    do {
        const float f = s.nextFrequency();
        more = s.observe(1e6f - (f-33500)*(f-33500), true, 20); ++count;
    } while(more);
    assert(!s.invalid() && count > 33 && count <= 230);
    assert(s.status() == 2 || s.status() == 5);
    assert(std::fabs(s.candidateFrequency() - 33500) < 2);
    assert(s.begin(33000, 33010, 0.5f, 1, 80, 9)); count = 0;
    do { ++count; more = s.observe(std::atan((s.nextFrequency()-32000.25f)*0.02f)*57.29578f, true); } while(more);
    assert(s.resolved() && count <= 80);
    assert(s.begin(33000, 33120, 0.5f, 0, 100, 9));
    assert(!s.observe(1, false) && s.status() == 4);
    assert(s.begin(33000, 33120, 0.5f, 0, 100, 9));
    assert(!s.observe(std::numeric_limits<float>::quiet_NaN(), true) && s.invalid());
    const float recorded[] = {.847116f,.853631f,.853044f,.857192f,.851216f,.850575f,.853462f,.855629f,.855172f};
    const auto a = analysePeakStage(recorded,9);
    assert(!a.significant);
    float q[9]; for (int i=0;i<9;++i) q[i] = 100 - (i-4)*(i-4);
    const auto fit = analysePeakStage(q,9);
    for (int i=0;i<9;++i) assert(std::fabs(fit.smooth[i]-q[i]) < 1e-3f);
    assert(fit.best == 4 && fit.significant);
}
