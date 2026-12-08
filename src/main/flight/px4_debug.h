#pragma once
#include "indiflight_ekf2.h"

typedef struct {
    uint32_t imuUs, gyroDtUs, accelDtUs, clip;
    float deltaAngle[3], deltaVelocity[3];
    uint32_t evUs, evReceiveUs;
    int32_t evQuality;
    uint32_t evReset;
    float evPos[3], evVel[3], evQuat[4], evVariance[9];
    uint32_t flowUs, flowQuality, rangeUs, rangeQuality;
    float los[2], flowGyro[2], rangeM;
} px4DebugInput_t;

typedef struct {
    uint32_t sampleUs, horizonUs, source, generation, flags, fusion;
    uint32_t xyResets, zResets, attitudeResets;
    float pos[3], vel[3], quat[4], accelBias[3], gyroBias[3], hagl;
} px4DebugState_t;

typedef struct {
    uint32_t revision, pending;
    ifekf_tuning_t tuning;
} px4DebugConfig_t;

void px4DebugReadInput(px4DebugInput_t *out);
void px4DebugReadState(px4DebugState_t *out);
void px4DebugReadConfig(px4DebugConfig_t *out);
bool px4DebugSetConfig(uint32_t revision, const ifekf_tuning_t *tuning);
