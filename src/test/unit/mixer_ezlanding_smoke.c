#include <assert.h>
#include <stdio.h>
#include "flight/mixer_ezlanding.h"

#define NEAR(a, b) assert(fabsf((a) - (b)) < 1.0e-5f)

int main(void)
{
    const ezLandingMix_t quiet = ezLandingMix(.3f, -.01f, .01f, 0.0f, .15f, .25f);
    NEAR(quiet.throttle, .3f); NEAR(quiet.scale, 1.0f);
    const ezLandingMix_t bump = ezLandingMix(0.0f, -.5f, .5f, 0.0f, .15f, .25f);
    NEAR(bump.throttle, .15f); NEAR(bump.scale, .3f); NEAR(bump.range, 1.0f);
    const ezLandingMix_t descent = ezLandingMix(.3f, -.5f, .5f, 0.0f, .15f, .25f);
    NEAR(descent.throttle, .3f); NEAR(descent.scale, .6f);
    const ezLandingMix_t steering = ezLandingMix(0.0f, -.8f, .8f, .25f, .15f, .25f);
    NEAR(steering.throttle, .5f); NEAR(steering.scale, .625f);
    const ezLandingMix_t zeroLimit = ezLandingMix(0.0f, -.5f, .5f, .8f, 0.0f, 0.0f);
    NEAR(zeroLimit.throttle, 0.0f); NEAR(zeroLimit.scale, 0.0f); NEAR(zeroLimit.range, 1.0f);

    // Sweep both endpoint signs and asymmetric mixes, including exact zero and
    // saturated control. Pilot input and deflection limit only throttle uplift.
    for (int n = 0; n <= 20; ++n) for (int x = 0; x <= 20; ++x)
        for (int r = 0; r <= 20; ++r) for (int s = 0; s <= 10; ++s) {
            const float minMix = -n * .1f, maxMix = x * .1f;
            const float throttle = r * .05f, stick = s * .1f;
            const ezLandingMix_t e = ezLandingMix(throttle, minMix, maxMix, stick, .15f, .25f);
            assert(isfinite(e.range) && e.range >= 0 && e.range <= 1);
            assert(e.scale >= 0 && e.scale <= 1);
            assert(e.throttle + minMix * e.scale >= -1.0e-6f);
            assert(e.throttle + maxMix * e.scale <= 1.000001f);
            const float ceiling = fmaxf(throttle, fmaxf(.15f, fminf(1, stick / .25f)));
            assert(e.throttle <= ceiling + 1.0e-6f);
        }
    puts("EzLanding: scenario checks and 101871 endpoint/authority cases passed");
    return 0;
}
