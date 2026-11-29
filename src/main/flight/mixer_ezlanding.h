/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <math.h>

// Throttle-based EzLanding, adapted from Betaflight 4.5 (PR #12094).
// Inputs: pilot/boosted throttle and stick fraction [0,1]; min <= 0 <= max.
// This port uses pilot stick authority only; there is no GPS speed dependency.
typedef struct ezLandingMix_s {
    float throttle;
    float scale;
    float range;
} ezLandingMix_t;

static inline ezLandingMix_t ezLandingMix(float throttle, float minMix, float maxMix,
    float stick, float baseLimit, float stickThreshold)
{
    const float spread = maxMix - minMix;
    const float normal = 1.0f / fmaxf(1.0f, spread);
    const float stickLimit = stickThreshold > 0.0f ? fminf(1.0f, stick / stickThreshold) : 0.0f;
    const float down = -minMix * normal;
    const float headroom = fmaxf(0.0f, 1.0f - maxMix * normal);
    const float upper = fminf(headroom, fmaxf(throttle, fmaxf(baseLimit, stickLimit)));
    const float limitedScale = down > upper ? upper / down : 1.0f;
    const float lower = fminf(upper, down);

    return (ezLandingMix_t) {
        .throttle = fminf(upper, fmaxf(lower, throttle)),
        .scale = normal * limitedScale,
        // Saturation signal for PID anti-windup. Callers saturate their response
        // at 1, so no reciprocal (or infinity) is needed when authority is cut.
        .range = limitedScale < 1.0f ? 1.0f : fminf(1.0f, spread),
    };
}
