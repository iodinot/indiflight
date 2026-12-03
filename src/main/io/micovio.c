// SPDX-License-Identifier: GPL-3.0-or-later
#include <math.h>
#include <string.h>
#include "io/micovio.h"
#include "checksum.h"

static micoVio_t sensor;
static uint8_t packet[267]; // 10-byte MAVLink2 header, up to 255 payload bytes and CRC16.
static unsigned used;
static uint32_t lastByte;
static uint8_t lastPoseReset;

const micoVio_t *micoVioStatus(void) { return &sensor; }

static float readFloat(const uint8_t *p)
{
    float value;
    memcpy(&value, p, sizeof(value));
    return value;
}

static micoEvent_e odometry(const uint8_t *p, unsigned length, uint32_t now)
{
    sensor.odometry++;
    sensor.frame = length > 228 ? p[228] : 0;
    sensor.child = length > 229 ? p[229] : 0;
    sensor.reset = length > 230 ? p[230] : 0;
    sensor.quality = length > 232 ? (int8_t)p[232] : 0;
    uint64_t stamp;
    memcpy(&stamp, p, sizeof(stamp));
    // A zero quality means unknown; the installed sensor explicitly reports positive quality when tracking.
    if (length != 233 || sensor.quality < 1 || sensor.quality > 100 || !stamp ||
        sensor.frame != 20 || sensor.child != 12) return MICO_INVALID;
    float sample[10], v[3];
    for (unsigned i=0;i<3;i++) {
        sample[i] = readFloat(p+8+4*i);
        v[i] = readFloat(p+36+4*i);
        if (!isfinite(sample[i]) || fabsf(sample[i])>10000.f || !isfinite(v[i]) || fabsf(v[i])>100.f)
            return MICO_INVALID;
    }
    float n=0.f;
    for (unsigned i=0;i<4;i++) {
        sample[6+i]=readFloat(p+20+4*i);
        n+=sample[6+i]*sample[6+i];
    }
    if (!isfinite(n) || n<.96f || n>1.04f ||
        (sensor.reset == lastPoseReset && stamp <= sensor.stamp)) return MICO_INVALID;
    const float inv=1.f/sqrtf(n);
    for (unsigned i=6;i<10;i++) sample[i]*=inv;
    // Rodrigues form of q * v_body * conjugate(q).
    const float w=sample[6], x=sample[7], y=sample[8], z=sample[9];
    const float tx=2.f*(y*v[2]-z*v[1]), ty=2.f*(z*v[0]-x*v[2]), tz=2.f*(x*v[1]-y*v[0]);
    sample[3]=v[0]+w*tx+y*tz-z*ty;
    sample[4]=v[1]+w*ty+z*tx-x*tz;
    sample[5]=v[2]+w*tz+x*ty-y*tx;
    memcpy(sensor.pose,sample,sizeof(sample));
    lastPoseReset = sensor.reset;
    sensor.stamp=stamp;
    sensor.lastPoseUs=now;
    return MICO_POSE;
}

micoEvent_e micoVioByte(uint8_t byte, uint32_t now)
{
    if (now-lastByte>10000) used=0;
    lastByte=now;
    if (!used && byte!=0xfd) return MICO_NONE;
    packet[used++]=byte;
    if (used<10) return MICO_NONE;
    const unsigned length=packet[1];
    if (used<12+length) return MICO_NONE;
    used=0;
    const unsigned id=packet[7] | ((unsigned)packet[8]<<8) | ((unsigned)packet[9]<<16);
    if (packet[2] || (id!=331 && id!=132)) return MICO_NONE;
    uint16_t crc=crc_calculate(packet+1,9+length);
    crc_accumulate(id==331 ? 91 : 85,&crc);
    const uint8_t *p=packet+10;
    if (crc != (uint16_t)(p[length] | (p[length+1]<<8))) {
        sensor.crcErrors++;
        return MICO_NONE;
    }
    if (id==132 && length>=13 && p[12]==25) {
        sensor.rangeCm=p[8] | (p[9]<<8);
        sensor.ranges++;
        return MICO_RANGE;
    }
    if (id!=331 || length<8) return MICO_NONE;
    const micoEvent_e event=odometry(p,length,now);
    if (event==MICO_INVALID) sensor.invalid++;
    return event;
}
