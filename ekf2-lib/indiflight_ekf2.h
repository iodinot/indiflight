#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
enum ifekf_source { IFEKF_WAIT, IFEKF_MOCAP, IFEKF_VIO, IFEKF_FLOW };
typedef struct {
    enum ifekf_source source; // Selected by the firmware boot source manager.
    bool north_aligned;
    float flow_sensor_offset_frd[3]; // metres from IMU to optical centre
    float range_sensor_offset_frd[3];
    float min_flow_height_m, max_flow_height_m, max_flow_rate_rad_s;
    float min_range_m, max_range_m;
} ifekf_config_t;
typedef struct {
    uint64_t time_us; // Monotonic FC measurement time, including clock mapping.
    float pos[3], vel[3], quat_wxyz[4]; // Both vectors in local down-positive world.
    float pos_var[3], vel_var[3], att_var[3];
    int8_t quality; // -1 unknown or 0..100
    uint8_t reset_counter;
} ifekf_odometry_t;
typedef struct {
    uint64_t time_us;
    float pos[3], vel[3], quat_wxyz[4];
    float delta_xy[2], delta_z, delta_quat[4];
    uint8_t xy_resets, z_resets, quat_resets;
    bool attitude_valid, xy_valid, z_valid, vz_valid;
    bool ev_xy, ev_vel, ev_yaw, ev_height, flow, range_height;
    bool terrain_valid, range_terrain;
    float hagl, accel_bias[3], gyro_bias[3];
    uint64_t horizontal_fuse_us, vertical_fuse_us, fusion_horizon_us;
    uint64_t ev_velocity_fuse_us, ev_yaw_fuse_us;
} ifekf_state_t;

// All debug payload fields are 32-bit little endian on DMFC01.
typedef struct {
    float ev_delay_ms, ev_pos_noise, ev_vel_noise, ev_pos_gate, ev_vel_gate, heading_gate;
} ifekf_tuning_t;

typedef struct {
    uint32_t sample_us, last_fuse_us, flags;
    float innovation[3], test_ratio[3];
} ifekf_aid_debug_t;

enum { IFEKF_EV_XY, IFEKF_EV_Z, IFEKF_EV_VEL, IFEKF_EV_YAW, IFEKF_OPT_FLOW, IFEKF_RANGE, IFEKF_AID_COUNT };
void ifekf_get_tuning(ifekf_tuning_t *out);
bool ifekf_set_tuning(const ifekf_tuning_t *tuning);
void ifekf_read_aids(ifekf_aid_debug_t *aids, uint32_t *faults);
// Single instance. All calls must come from the estimator's scheduler context.
bool ifekf_init(const ifekf_config_t *config, uint64_t now);
bool ifekf_select(const ifekf_config_t *config);
void ifekf_deinit(void);
bool ifekf_imu(uint64_t now, const float da[3], float da_dt, const float dv[3], float dv_dt, uint8_t clipped_axes);
bool ifekf_odometry(enum ifekf_source source, const ifekf_odometry_t *sample);
bool ifekf_flow(uint64_t midpoint_us, const float los_rad_s[2], uint8_t quality);
bool ifekf_flow_with_gyro(uint64_t midpoint_us, const float los_rad_s[2], const float gyro_xy[2], uint8_t quality);
bool ifekf_range(uint64_t sample_us, float metres, int8_t quality);
bool ifekf_motion(uint64_t sample_us, bool in_air, bool at_rest);
bool ifekf_read(ifekf_state_t *state);
#ifdef __cplusplus
}
#endif
