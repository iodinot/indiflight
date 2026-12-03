/*
 * 
 *
 * Copyright 2023 Robin Ferede (Delft University of Technology)
 * Copyright 2024 Till Blaha (Delft University of Technology)
 *     Improved integration with legacy estimator, added parameters
 *
 * This file is part of Indiflight.
 *
 * Indiflight is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Indiflight is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.
 *
 * If not, see <https://www.gnu.org/licenses/>.
 */

#include "ekf.h"
#ifdef USE_FLOW_COLD_START
#include "flight/flow_position.h"
#endif

#include "flight/policy_observation.h"
#include "io/external_pos.h"  		// for extPosNed
#include "fc/runtime_config.h"		// for FLIGHT_MODE
#include "common/maths.h"      		// for DEGREES_TO_RADIANS
#include "sensors/gyro.h"			// for gyro
#include "sensors/acceleration.h"   // for acc
#include "imu.h"                    // for fallback if no GPS

#include "pg/pg_ids.h"              // for config

#ifdef USE_EKF

#ifndef USE_ACC
#error "USE_EKF requires USE_ACC"
#endif

#ifndef USE_GYRO
#error "USE_EKF requires USE_GYRO"
#endif

#ifndef USE_GPS_PI
#error "USE_EKF requires USE_GPS_PI"
#endif

#ifndef DEFAULT_EKF_USE_ATTITUDE_ESTIMATE
#define DEFAULT_EKF_USE_ATTITUDE_ESTIMATE 0
#endif
#ifndef DEFAULT_EKF_USE_POSITION_ESTIMATE
#define DEFAULT_EKF_USE_POSITION_ESTIMATE 0
#endif

PG_REGISTER_WITH_RESET_TEMPLATE(ekfConfig_t, ekfConfig, PG_EKF_CONFIG, 0);
PG_RESET_TEMPLATE(ekfConfig_t, ekfConfig, 
    .use_attitude_estimate = DEFAULT_EKF_USE_ATTITUDE_ESTIMATE,
    .use_position_estimate = DEFAULT_EKF_USE_POSITION_ESTIMATE,
    .use_angle_measurements = { 1, 1, 1 },
    .proc_noise_acc = { 5000, 5000, 5000 },
    .proc_noise_gyro = { 1000, 1000, 1000 },
    .meas_noise_position = { 10, 10, 10 },
    .meas_noise_angles = { 100, 100, 100 },
    .meas_delay = 0,
); 

bool ekf_initialized = false;
timeUs_t lastTimeUs = 0;
static timeUs_t lastUpdateTimestamp = 0;

#ifdef USE_POLICY_OBSERVATION
static policyTimestamp_t policyFusionTime;
static uint32_t policyEkfGeneration;

uint32_t ekfPolicyFusionAge(timeUs_t now, uint32_t *generation)
{
    *generation = policyEkfGeneration;
    return policyTimestampAge(&policyFusionTime, now);
}
#endif

#ifdef USE_EKF_BENCH_RECOVERY
// Disarmed and RX-loss only. Preserve the previous origin for bounded prediction.
#define EKF_BENCH_FRESH_US 120000
#define EKF_BENCH_HOLD_US 1000000
#define EKF_BENCH_MAX_TICK_US 50000
#define EKF_BENCH_GOOD_FRAMES 5
#define EKF_BENCH_MAX_RESIDUAL_M 0.20f
#define EKF_BENCH_MAX_ANGLE_RAD 0.20f
#define EKF_BENCH_MAX_POS_VARIANCE 0.0625f
static bool benchActive, benchCoasting, benchLocked;
static unsigned benchGoodFrames;
static timeUs_t benchLastGood, benchLastFused;
static float benchFusedPosition[3], benchFusedAttitude[3];
static timeUs_t benchFixtureStart;
static bool benchFixturePending;

static bool benchAllowedNow(void)
{
    return !ARMING_FLAG(ARMED) && (getArmingDisableFlags() & ARMING_DISABLED_RX_FAILSAFE);
}

static bool benchFixtureImuStill(void)
{
    const float gyroSquared = sq(gyro.gyroADCf[0]) + sq(gyro.gyroADCf[1]) + sq(gyro.gyroADCf[2]);
    const float gSquared = sq((float)acc.dev.acc_1G);
    const float accelSquared = sq(acc.accADCf[0]) + sq(acc.accADCf[1]) + sq(acc.accADCf[2]);
    return gyroSquared <= sq(5.f) && gSquared > 0.f &&
           accelSquared > .9f*gSquared && accelSquared < 1.1f*gSquared;
}

bool ekfBenchRequestFixtureRecovery(timeUs_t now)
{
    if (!benchActive || !benchAllowedNow() || !benchLocked || benchFixturePending ||
            cmpTimeUs(now, benchLastFused) > 6000000 || !benchFixtureImuStill()) {
        return false;
    }
    benchFixturePending = true;
    benchFixtureStart = now;
    benchGoodFrames = 0;
    lastUpdateTimestamp = extLatestMsgTime;
    return true;
}

static void benchRememberState(void)
{
    const float *x = ekf_get_X();
    for (unsigned i = 0; i < 3; i++) {
        benchFusedPosition[i] = x[i];
        benchFusedAttitude[i] = x[i+6];
    }
}

static bool benchAcceptFixturePose(timeUs_t now)
{
    if (!benchFixturePending) {
        return false;
    }
    if (cmpTimeUs(now, benchFixtureStart) > 600000 || !benchFixtureImuStill()) {
        benchFixturePending = false;
        return false;
    }
    if (extPosState != EXT_POS_NEW_MESSAGE || cmpTimeUs(extLatestMsgTime,lastUpdateTimestamp) <= 0) {
        return false;
    }
    lastUpdateTimestamp = extLatestMsgTime;
    float residual2 = 0.f, speed2 = 0.f;
    bool anglesOk = true;
    for (unsigned i = 0; i < 3; i++) {
        residual2 += sq(extPosNed.pos.A[i] - benchFusedPosition[i]);
        speed2 += sq(extPosNed.vel.A[i]);
        if (ekfConfig()->use_angle_measurements[i]) {
            const float d = remainderf(extPosNed.att.raw[i] - benchFusedAttitude[i], 2*M_PIf);
            anglesOk = anglesOk && fabsf(d) <= .15f;
        }
    }
    if (!(anglesOk && residual2 <= sq(.075f) && speed2 <= sq(.12f))) {
        benchFixturePending = false;
        return false;
    }
    if (cmpTimeUs(now,benchLastGood) > EKF_BENCH_FRESH_US) {
        benchGoodFrames = 0;
    }
    benchLastGood = now;
    return ++benchGoodFrames >= EKF_BENCH_GOOD_FRAMES;
}

bool ekfBenchPredicting(void)
{
    return benchActive && ekf_initialized && benchCoasting;
}

bool ekfBenchWithholdsVision(void)
{
    return benchActive && (benchCoasting || benchLocked);
}

static void benchLock(void)
{
    ekf_initialized = false;
    benchLocked = true;
    benchFixturePending = false;
    benchCoasting = false;
    benchGoodFrames = 0;
}

static bool benchPositionBounded(void)
{
    const float *x = ekf_get_X();
    for (unsigned i = 0; i < N_STATES; i++) {
        if (!isfinite(x[i])) {
            return false;
        }
    }
    for (unsigned i = 0; i < 3; i++) {
        const float variance = ekf_P_index(i, i);
        if (!(variance >= 0.0f && variance <= EKF_BENCH_MAX_POS_VARIANCE)) {
            return false;
        }
    }
    return true;
}

static bool benchAcceptMeasurement(timeUs_t now)
{
    // Gate the innovation, not velocity: ordinary high-speed motion is not a fault.
    const float *x = ekf_get_X();
    float residual2 = 0.0f;
    for (unsigned i = 0; i < 3; i++) {
        residual2 += sq(extPosNed.pos.A[i] - x[i]);
    }
    bool compatible = residual2 <= sq(EKF_BENCH_MAX_RESIDUAL_M);
    for (unsigned i = 0; i < 3; i++) {
        if (ekfConfig()->use_angle_measurements[i]) {
            const float delta = remainderf(extPosNed.att.raw[i] - x[6 + i], 2.0f * M_PIf);
            compatible = compatible && fabsf(delta) <= EKF_BENCH_MAX_ANGLE_RAD;
        }
    }
    if (!compatible) {
        benchCoasting = true;
        benchGoodFrames = 0;
        return false;
    }
    if (benchCoasting) {
        if (cmpTimeUs(now, benchLastGood) > EKF_BENCH_FRESH_US) {
            benchGoodFrames = 0;
        }
        benchLastGood = now;
        if (++benchGoodFrames < EKF_BENCH_GOOD_FRAMES) {
            return false;
        }
    }
    benchCoasting = false;
    benchGoodFrames = 0;
    benchLastFused = now;
    return true;
}
#endif

float ekf_Z[N_MEASUREMENTS] = {0.};
float ekf_U[N_INPUTS] = {0.};

// EKF history buffers
#define EKF_HISTORY_SIZE 10 // 10 --> at 500Hz this is 20ms
float ekf_t_history[EKF_HISTORY_SIZE];							// time in seconds
float ekf_X_history[EKF_HISTORY_SIZE][N_STATES];				// state vector
float ekf_P_history[EKF_HISTORY_SIZE][N_STATES*(N_STATES+1)/2]; // covariance matrix
float ekf_U_history[EKF_HISTORY_SIZE][N_INPUTS];				// input vector
int ekf_history_index = 0;										// index

void ekf_add_to_history(float t) {
	ekf_history_index = (ekf_history_index + 1) % EKF_HISTORY_SIZE;		// increment index and wrap around
	// t
	ekf_t_history[ekf_history_index] = t;
	// ekf_X
	for (int i = 0; i < N_STATES; i++) {
		ekf_X_history[ekf_history_index][i] = ekf_get_X()[i];
	}
	// ekf_P
	for (int i = 0; i < N_STATES*(N_STATES+1)/2; i++) {
		ekf_P_history[ekf_history_index][i] = ekf_get_P()[i];
	}
	// ekf_U
	for (int i = 0; i < N_INPUTS; i++) {
		ekf_U_history[ekf_history_index][i] = ekf_U[i];
	}
}

// ekf update step that takes into account the time delay
void ekf_update_delayed(float Z[N_MEASUREMENTS], float t) {
	// find the first index in the history that is older than t
	int index = ekf_history_index;
	for (int i = 0; i < EKF_HISTORY_SIZE; i++) {
		index = (index - 1 + EKF_HISTORY_SIZE) % EKF_HISTORY_SIZE;
		if (ekf_t_history[index] < t) {
			break;
		}
	}
	// set the ekf state to the found state
	ekf_set_X(ekf_X_history[index]);
	ekf_set_P(ekf_P_history[index]);

	// prediction step to get to the exact time t
	ekf_predict(ekf_U_history[index], t - ekf_t_history[index]);

	// update step
	ekf_update(Z);

	// multiple prediction steps to get back to the current time
	for (int i = 0; i < EKF_HISTORY_SIZE; i++) {
		if (ekf_t_history[index+1] - ekf_t_history[index] > 0) {
			ekf_predict(ekf_U_history[index], ekf_t_history[index+1] - ekf_t_history[index]);
			index = (index + 1) % EKF_HISTORY_SIZE;
		} else {
			break;
		}
	}
}

#ifdef USE_MICOVIO
void ekfClearDisarmedMicoOrigin(void)
{
    if (ARMING_FLAG(ARMED)) return;
    ekf_initialized = false;
#ifdef USE_POLICY_OBSERVATION
    policyFusionTime = (policyTimestamp_t){0};
#endif
#ifdef USE_EKF_BENCH_RECOVERY
    benchActive = benchAllowedNow();
    benchLocked = benchCoasting = benchFixturePending = false;
    benchGoodFrames = 0;
#endif
}
#endif

void initEkf(timeUs_t currentTimeUs) {
	// set ekf parameters
	ekf_use_phi = ekfConfig()->use_angle_measurements[0];
	ekf_use_theta = ekfConfig()->use_angle_measurements[1];
	ekf_use_psi = ekfConfig()->use_angle_measurements[2];

	// process noise covariance
	float Q[N_INPUTS] = {
		((float) ekfConfig()->proc_noise_acc[0]) * 1e-4f, // ax
		((float) ekfConfig()->proc_noise_acc[1]) * 1e-4f, // ay
		((float) ekfConfig()->proc_noise_acc[2]) * 1e-4f, // az
		((float) ekfConfig()->proc_noise_gyro[0]) * 1e-4f, // p
		((float) ekfConfig()->proc_noise_gyro[1]) * 1e-4f, // q
		((float) ekfConfig()->proc_noise_gyro[2]) * 1e-4f // r
	};

	// measurement noise covariance
	float R[N_MEASUREMENTS] = {
		((float) ekfConfig()->meas_noise_position[0]) * 1e-4f, // posN
		((float) ekfConfig()->meas_noise_position[1]) * 1e-4f, // posE
		((float) ekfConfig()->meas_noise_position[2]) * 1e-4f, // posD
		((float) ekfConfig()->meas_noise_angles[0]) * 1e-4f, // phi
		((float) ekfConfig()->meas_noise_angles[1]) * 1e-4f, // theta
		((float) ekfConfig()->meas_noise_angles[2]) * 1e-4f, // psi
	};

	// sets initial state to the latest external pos and att
	float X0[N_STATES] = {
		extPosNed.pos.V.X,
		extPosNed.pos.V.Y,
		extPosNed.pos.V.Z,
		0., 0., 0., // vel
		extPosNed.att.angles.roll,
		extPosNed.att.angles.pitch,
		extPosNed.att.angles.yaw,
		0., 0., 0., 0., 0., 0. // acc and gyro biases
	};

#ifdef USE_MICOVIO
    if (flowPositionGet()->source == FLOW_BOOT_MICOVIO) {
        // The first fix after a disarmed reset can arrive during a climb.
        for (unsigned axis = 0; axis < 3; axis++) X0[3 + axis] = extPosNed.vel.A[axis];
    }
#endif

	// sets initial covariance to 1
	float P_diag0[N_STATES] = {
		1., 1., 1., // pos
		1., 1., 1., // vel
		1., 1., 1., // att
		1., 1., 1., 1., 1., 1. // acc and gyro biases (to turn off bias estimation, set these to 0)!
	};

    ekf_Z[5] = extPosNed.att.angles.yaw;
	
	// initialize ekf
	ekf_set_Q(Q);
	ekf_set_R(R);
	ekf_set_X(X0);
	ekf_set_P_diag(P_diag0);
#ifdef USE_POLICY_OBSERVATION
    policyEkfGeneration++;
    policyTimestampRecord(&policyFusionTime, currentTimeUs);
#endif
	ekf_initialized = true;
	lastTimeUs = currentTimeUs;
	// The initial pose has already been consumed. Reset this on reacquisition,
	// including when the companion's timestamp has restarted after a dropout.
	lastUpdateTimestamp = extLatestMsgTime;
}

void runEkf(timeUs_t currentTimeUs) {
	// PREDICTION STEP
    // FRD frame's, which we have now everywhere in INDIFlight
	ekf_U[0] = GRAVITYf * ((float)acc.accADCf[0]) / ((float)acc.dev.acc_1G);
	ekf_U[1] = GRAVITYf * ((float)acc.accADCf[1]) / ((float)acc.dev.acc_1G);
	ekf_U[2] = GRAVITYf * ((float)acc.accADCf[2]) / ((float)acc.dev.acc_1G);
	ekf_U[3] = DEGREES_TO_RADIANS(gyro.gyroADCf[0]);
	ekf_U[4] = DEGREES_TO_RADIANS(gyro.gyroADCf[1]);
	ekf_U[5] = DEGREES_TO_RADIANS(gyro.gyroADCf[2]);

	// add to history (will be used in the update step)
	// ekf_add_to_history(currentTimeUs * 1e-6);

	// PREDICTION STEP
	float dt = (currentTimeUs - lastTimeUs) * 1e-6;
	ekf_predict(ekf_U, dt);
#ifdef USE_EKF_BENCH_RECOVERY
    if (benchActive && benchCoasting && !benchPositionBounded()) {
        benchLock();
        lastTimeUs = currentTimeUs;
        return;
    }
#endif

	// UPDATE STEP 			(only when new measurement is available)
    if (extPosState != EXT_POS_NO_SIGNAL && cmpTimeUs(extLatestMsgTime, lastUpdateTimestamp) > 0) {
        lastUpdateTimestamp = extLatestMsgTime;
#ifdef USE_EKF_BENCH_RECOVERY
        if (benchActive && !benchAcceptMeasurement(currentTimeUs)) {
            lastTimeUs = currentTimeUs;
            return;
        }
#endif
		ekf_Z[0] = extPosNed.pos.V.X;
		ekf_Z[1] = extPosNed.pos.V.Y;
		ekf_Z[2] = extPosNed.pos.V.Z;
		ekf_Z[3] = extPosNed.att.angles.roll;
		ekf_Z[4] = extPosNed.att.angles.pitch;

		// fix yaw discontinuity (rad)
		float delta_psi = extPosNed.att.angles.yaw - ekf_Z[5];
		while (delta_psi > M_PI) {
			delta_psi -= 2 * M_PI;
		}
		while (delta_psi < -M_PI) {
			delta_psi += 2 * M_PI;
		}

		ekf_Z[5] += delta_psi;

		// old update:
		ekf_update(ekf_Z);
#ifdef USE_POLICY_OBSERVATION
        policyTimestampRecord(&policyFusionTime, currentTimeUs);
#endif
#ifdef USE_EKF_BENCH_RECOVERY
        if (benchActive) {
            benchRememberState();
        }
#endif

		// new update that takes into account the time delay:
		// ekf_update_delayed(ekf_Z, extLatestMsgTime * 1e-6);
		// float delay = ((float) ekfConfig()->meas_delay) * 1e-3f; // in seconds
		// ekf_update_delayed(ekf_Z, currentTimeUs * 1e-6 - delay);
	} 
	// else {
	// 	// no new measurement available, only predict
	// 	float dt = (currentTimeUs - lastTimeUs) * 1e-6;
	// 	ekf_predict(ekf_U, dt);
	// }
	lastTimeUs = currentTimeUs;
}

void updateEkf(timeUs_t currentTimeUs) {
#ifdef USE_EKF_BENCH_RECOVERY
    const bool benchAllowed = benchAllowedNow();
    if (benchAllowed != benchActive) {
        // Never move a bench estimator state into the flight-control path, or vice versa.
        benchActive = benchAllowed;
        benchFixturePending = false;
        benchCoasting = false;
        benchGoodFrames = 0;
        ekf_initialized = false;
    }
    if (benchActive) {
        if (ekf_initialized) {
            const timeDelta_t age = cmpTimeUs(currentTimeUs, benchLastFused);
            if (age >= EKF_BENCH_HOLD_US || cmpTimeUs(currentTimeUs, lastTimeUs) > EKF_BENCH_MAX_TICK_US) {
                benchLock();
            } else {
                benchCoasting = benchCoasting || age >= EKF_BENCH_FRESH_US || extPosState == EXT_POS_NO_SIGNAL;
                runEkf(currentTimeUs);
            }
        } else if ((!benchLocked && extPosState == EXT_POS_NEW_MESSAGE) || benchAcceptFixturePose(currentTimeUs)) {
            benchLocked = false;
            benchFixturePending = false;
            benchGoodFrames = 0;
            benchLastFused = currentTimeUs;
            initEkf(currentTimeUs);
            benchRememberState();
        }
    } else
#endif
    {
        if (extPosState == EXT_POS_NO_SIGNAL) {
            ekf_initialized = false;
        } else if (!ekf_initialized) {
            initEkf(currentTimeUs);
        } else {
            runEkf(currentTimeUs);
        }
    }

    // run fallback in advance so it doesnt lose sync
    imuUpdateAttitude(currentTimeUs);

#ifdef USE_FLOW_COLD_START
    const flowPosition_t *flow = flowPositionGet();
    if (flow->source == FLOW_BOOT_FLOW || flow->source == FLOW_BOOT_WAIT) {
        const float scale = GRAVITYf * acc.dev.acc_1G_rec;
        fp_vector_t accel = { .A = {acc.accADCf[0] * scale, acc.accADCf[1] * scale, acc.accADCf[2] * scale} };
        rotate_vector_with_rotationMatrix(&accel, &rMat);
        accel.V.Z += GRAVITYf;
        flowPositionUpdate(currentTimeUs, imuHasFlowAttitude() && scale > 0.f,
            mtf01pGetStatus(), mtf01pGetFlags(), &rMat,
            DEGREES_TO_RADIANS(gyro.gyroADCf[0]), DEGREES_TO_RADIANS(gyro.gyroADCf[1]), &accel);
    }
    if (flowPositionUsable(currentTimeUs) && extPosState == EXT_POS_NO_SIGNAL) {
        setPositionState(flow->pos, flow->vel);
    } else if (extPosState == EXT_POS_NO_SIGNAL && flowPositionHeightFresh(currentTimeUs)) {
        posEstNed.V.Z = flow->pos.V.Z;
        velEstNed.V.Z = flow->vel.V.Z;
    }
#endif

    // update system state with EKF data, if possible and configured
    if (ekf_initialized && (extPosState != EXT_POS_NO_SIGNAL)
#ifdef USE_EKF_BENCH_RECOVERY
            && !ekfBenchPredicting()
#endif
        ) {
        // additional safety check: use EKF only, if recent update from optitrack
        float *ekf_X = ekf_get_X();

        if (ekfConfig()->use_attitude_estimate) {
            fp_quaternion_t q;
            fp_euler_t e = { .angles.roll = ekf_X[6], .angles.pitch = ekf_X[7], .angles.yaw = ekf_X[8] }; // rad
            quaternion_of_fp_euler(&q, &e);
            setAttitudeWithQuaternion(&q);
        }

        if (ekfConfig()->use_position_estimate) {
            fp_vector_t posNed_set;
            posNed_set.V.X = ekf_X[0];
            posNed_set.V.Y = ekf_X[1];
            posNed_set.V.Z = ekf_X[2];

            fp_vector_t velNed_set;
            velNed_set.V.X = ekf_X[3];
            velNed_set.V.Y = ekf_X[4];
            velNed_set.V.Z = ekf_X[5];

            setPositionState(posNed_set, velNed_set);
        }
    }
}

#endif // USE_EKF
