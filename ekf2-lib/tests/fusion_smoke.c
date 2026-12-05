#include "../indiflight_ekf2.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int run(enum ifekf_source src)
{
    ifekf_config_t config = {0};
    config.source = src;
    config.north_aligned = src == IFEKF_MOCAP;
    config.min_flow_height_m = config.min_range_m = 0.08f;
    config.max_flow_height_m = config.max_range_m = 4.f;
    config.max_flow_rate_rad_s = 5.f;
    const uint64_t start = 1000000;
    if (!ifekf_init(&config, start)) return 1;
    float da[3] = {0}, dv[3] = {0,0,-0.0196133f};
    ifekf_odometry_t ext = {0};
    ext.quat_wxyz[0] = 1.f;
    ext.quality = 100;
    for (int i = 0; i < 3; ++i) {
        ext.pos_var[i] = ext.vel_var[i] = 0.0025f;
        ext.att_var[i] = 0.0004f;
    }
    ifekf_state_t state = {0};
    for (unsigned i = 1; i <= 7000; ++i) {
        const uint64_t t = start + i * 2000ULL;
        if (!ifekf_imu(t, da, .002f, dv, .002f, 0)) return 2;
        if (i % 10 == 0) {
            if (!ifekf_motion(t, i >= 2500, i < 2500)) return 3;
            ext.time_us = t;
            if (src == IFEKF_FLOW) {
                float los[2] = {0,0};
                if (!ifekf_range(t,.55f,100) || !ifekf_flow(t-5000,los,220)) return 4;
                if (ifekf_odometry(IFEKF_MOCAP,&ext)) return 5;
            } else {
                if (!ifekf_odometry(src,&ext) || ifekf_odometry(src,&ext)) return 6;
                if (ifekf_odometry(src == IFEKF_VIO ? IFEKF_MOCAP : IFEKF_VIO,&ext)) return 7;
            }
        }
    }
    if (!ifekf_read(&state)) return 8;
    printf("terrain=%d rng_terrain=%d hagl=%.3f horizontal_fuse_us=%llu vertical_fuse_us=%llu\n",
           state.terrain_valid,state.range_terrain,state.hagl,
           (unsigned long long)state.horizontal_fuse_us,(unsigned long long)state.vertical_fuse_us);
    printf("source=%d attitude=%d xy=%d z=%d ev_pos=%d ev_vel=%d ev_yaw=%d ev_height=%d flow=%d range_height=%d speed=%.5f\n",
           src,state.attitude_valid,state.xy_valid,state.z_valid,state.ev_xy,state.ev_vel,
           state.ev_yaw,state.ev_height,state.flow,state.range_height,
           sqrtf(state.vel[0]*state.vel[0]+state.vel[1]*state.vel[1]+state.vel[2]*state.vel[2]));
    if (!state.attitude_valid || !state.xy_valid || !state.z_valid || !isfinite(state.pos[2])) return 9;
    if (src == IFEKF_FLOW) return state.flow && state.range_height && !state.ev_xy ? 0 : 10;
    return state.ev_xy && state.ev_vel && state.ev_yaw && state.ev_height && !state.flow ? 0 : 11;
}

int main(int argc, char **argv)
{
    if (argc != 2) return 12;
    if (!strcmp(argv[1],"mocap")) return run(IFEKF_MOCAP);
    if (!strcmp(argv[1],"vio")) return run(IFEKF_VIO);
    if (!strcmp(argv[1],"flow")) return run(IFEKF_FLOW);
    return 12;
}
