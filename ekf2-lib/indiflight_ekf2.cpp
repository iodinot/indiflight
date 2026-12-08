#include "indiflight_ekf2.h"
#include "aux_global.h"
#include "ekf.h"
#include <new>

namespace {
alignas(Ekf) unsigned char storage[sizeof(Ekf)];
Ekf *filter;
ifekf_config_t config;
uint64_t imu_time, ev_time, flow_time, range_time, motion_time;

constexpr estimator::parameters defaults{};
ifekf_tuning_t tuning{0.f, defaults.ev_pos_noise, defaults.ev_vel_noise,
                     defaults.ev_pos_innov_gate, defaults.ev_vel_innov_gate,
                     defaults.heading_innov_gate};

bool inRange(float value, float low, float high)
{
    return std::isfinite(value) && value >= low && value <= high;
}

bool finite3(const float *v)
{
    return v && std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}
bool variances(const float *v)
{
    return finite3(v) && v[0] > 0 && v[1] > 0 && v[2] > 0;
}
bool spans(float low, float high)
{
    return std::isfinite(low) && std::isfinite(high) && low >= 0 && high > low;
}
bool admission(uint64_t stamp, uint64_t previous)
{
    return filter && stamp > previous && stamp <= imu_time;
}
}
void ifekf_get_tuning(ifekf_tuning_t *out) { *out = tuning; }

bool ifekf_set_tuning(const ifekf_tuning_t *value)
{
    if (!inRange(value->ev_delay_ms, 0.f, 30.f) ||
        !inRange(value->ev_pos_noise, .01f, 2.f) ||
        !inRange(value->ev_vel_noise, .01f, 3.f) ||
        !inRange(value->ev_pos_gate, 1.f, 10.f) ||
        !inRange(value->ev_vel_gate, 1.f, 10.f) ||
        !inRange(value->heading_gate, 1.f, 10.f)) return false;

    tuning = *value;
    return true;
}

template<typename Aid>
static void copyAid(ifekf_aid_debug_t &out, const Aid &aid, const float *innovation,
                    const float *test_ratio, unsigned axes)
{
    out = {};
    out.sample_us = aid.timestamp_sample;
    out.last_fuse_us = aid.time_last_fuse;
    out.flags = (aid.timestamp_sample ? 1 : 0) | (aid.fused ? 2 : 0) |
                (aid.innovation_rejected ? 4 : 0);
    for (unsigned axis = 0; axis < axes; ++axis) {
        out.innovation[axis] = innovation[axis];
        out.test_ratio[axis] = test_ratio[axis];
    }
}

void ifekf_read_aids(ifekf_aid_debug_t *aids, uint32_t *faults)
{
    *faults = 0;
    for (unsigned i = 0; i < IFEKF_AID_COUNT; ++i) aids[i] = {};
    if (!filter) return;
    *faults = filter->fault_status().value;
    const auto &xy = filter->aid_src_ev_pos();
    const auto &z = filter->aid_src_ev_hgt();
    const auto &vel = filter->aid_src_ev_vel();
    const auto &yaw = filter->aid_src_ev_yaw();
    const auto &flow = filter->aid_src_optical_flow();
    const auto &range = filter->aid_src_rng_hgt();
    copyAid(aids[IFEKF_EV_XY], xy, xy.innovation, xy.test_ratio, 2);
    copyAid(aids[IFEKF_EV_Z], z, &z.innovation, &z.test_ratio, 1);
    copyAid(aids[IFEKF_EV_VEL], vel, vel.innovation, vel.test_ratio, 3);
    copyAid(aids[IFEKF_EV_YAW], yaw, &yaw.innovation, &yaw.test_ratio, 1);
    copyAid(aids[IFEKF_OPT_FLOW], flow, flow.innovation, flow.test_ratio, 2);
    copyAid(aids[IFEKF_RANGE], range, &range.innovation, &range.test_ratio, 1);
}

bool ifekf_select(const ifekf_config_t *cfg)
{
    if (!filter || !cfg || cfg->source < IFEKF_WAIT || cfg->source > IFEKF_FLOW ||
        (config.source != IFEKF_WAIT && cfg->source != config.source)) return false;
    const bool flow = cfg->source == IFEKF_FLOW;
    if (flow && (!finite3(cfg->flow_sensor_offset_frd) || !finite3(cfg->range_sensor_offset_frd)
        || !spans(cfg->min_flow_height_m, cfg->max_flow_height_m)
        || !spans(cfg->min_range_m, cfg->max_range_m)
        || !std::isfinite(cfg->max_flow_rate_rad_s) || cfg->max_flow_rate_rad_s <= 0)) return false;
    auto &p = *filter->getParamHandle();
    // The boot source manager owns input selection. The bridge supplies sampling times.
    p.ev_ctrl = flow || cfg->source == IFEKF_WAIT ? 0 : (int(estimator::EvCtrl::HPOS) | int(estimator::EvCtrl::VPOS)
                          | int(estimator::EvCtrl::VEL) | int(estimator::EvCtrl::YAW));
    p.ev_delay_ms = tuning.ev_delay_ms;
    p.ev_pos_noise = tuning.ev_pos_noise;
    p.ev_vel_noise = tuning.ev_vel_noise;
    p.ev_pos_innov_gate = tuning.ev_pos_gate;
    p.ev_vel_innov_gate = tuning.ev_vel_gate;
    p.heading_innov_gate = tuning.heading_gate;
    p.delay_max_ms = 160.f; // NX accepts up to 120 ms capture age, plus FC parsing and scheduling.
    p.flow_delay_ms = 0;
    p.range_delay_ms = 0;
    p.flow_ctrl = flow;
    p.rng_ctrl = int(flow ? estimator::RngCtrl::ENABLED : estimator::RngCtrl::DISABLED);
    p.height_sensor_ref = int(flow ? estimator::HeightSensor::RANGE : estimator::HeightSensor::EV);
    p.baro_ctrl = 0;
    p.gnss_ctrl = 0;
    p.mag_fusion_type = int(estimator::MagFuseType::NONE);
    if (flow) {
        p.flow_pos_body = Vector3f(cfg->flow_sensor_offset_frd);
        p.rng_pos_body = Vector3f(cfg->range_sensor_offset_frd);
        filter->set_optical_flow_limits(cfg->max_flow_rate_rad_s, cfg->min_flow_height_m, cfg->max_flow_height_m);
        filter->set_rangefinder_limits(cfg->min_range_m, cfg->max_range_m);
        p.flow_qual_min = p.flow_qual_min_gnd = 77;
    }
    config = *cfg;
    return true;
}
bool ifekf_init(const ifekf_config_t *cfg, uint64_t now)
{
    if (filter || !cfg || !now) return false;
    ekf2_set_clock(now);
    filter = new (storage) Ekf();
    if (!ifekf_select(cfg) || !filter->init(now)) {
        filter->~Ekf();
        filter = nullptr;
        config = {};
        return false;
    }
    imu_time = now;
    return true;
}
bool ifekf_imu(uint64_t now, const float da[3], float da_dt, const float dv[3], float dv_dt, uint8_t clipped)
{
    if (!filter || now <= imu_time || !finite3(da) || !finite3(dv) || !std::isfinite(da_dt)
        || !std::isfinite(dv_dt) || da_dt <= 0 || dv_dt <= 0) return false;
    estimator::imuSample s{};
    s.time_us = now;
    s.delta_ang = Vector3f(da);
    s.delta_vel = Vector3f(dv);
    s.delta_ang_dt = da_dt;
    s.delta_vel_dt = dv_dt;
    for (unsigned i=0; i<3; ++i) s.delta_vel_clipping[i] = clipped & (1u<<i);
    imu_time = now;
    ekf2_set_clock(now);
    filter->setIMUData(s);
    filter->update();
    return true;
}
void ifekf_deinit(void)
{
    if (filter) filter->~Ekf();
    filter = nullptr;
    config = {};
    imu_time = ev_time = flow_time = range_time = motion_time = 0;
}
bool ifekf_odometry(ifekf_source source, const ifekf_odometry_t *input)
{
    if (!input || !admission(input->time_us, ev_time) || source != config.source || (source != IFEKF_MOCAP && source != IFEKF_VIO)
        || !finite3(input->pos) || !finite3(input->vel) || !variances(input->pos_var)
        || !variances(input->vel_var) || !variances(input->att_var)
        || input->quality < -1 || input->quality > 100) return false;
    Quatf q(input->quat_wxyz);
    if (!q.isAllFinite() || std::fabs(q.norm_squared() - 1.f) > .04f) return false;
    estimator::extVisionSample s{};
    s.time_us = input->time_us;
    s.pos = Vector3f(input->pos);
    s.vel = Vector3f(input->vel);
    s.quat = q.normalized();
    s.position_var = Vector3f(input->pos_var);
    s.velocity_var = Vector3f(input->vel_var);
    s.orientation_var = Vector3f(input->att_var);
    s.pos_frame = config.north_aligned ? estimator::PositionFrame::LOCAL_FRAME_NED : estimator::PositionFrame::LOCAL_FRAME_FRD;
    s.vel_frame = config.north_aligned ? estimator::VelocityFrame::LOCAL_FRAME_NED : estimator::VelocityFrame::LOCAL_FRAME_FRD;
    s.quality = input->quality;
    s.reset_counter = input->reset_counter;
    filter->setExtVisionData(s);
    ev_time = s.time_us;
    return true;
}
bool ifekf_flow(uint64_t stamp, const float los[2], uint8_t quality)
{
    return ifekf_flow_with_gyro(stamp, los, nullptr, quality);
}
bool ifekf_flow_with_gyro(uint64_t stamp, const float los[2], const float gyro_xy[2], uint8_t quality)
{
    if (!admission(stamp,flow_time) || config.source != IFEKF_FLOW || !los
        || !std::isfinite(los[0]) || !std::isfinite(los[1])) return false;
    estimator::flowSample s{};
    s.time_us = stamp;
    s.flow_rate = Vector2f(los);
    s.gyro_rate.setAll(NAN); // MTF MSP has no gyro sample. Use the flight controller IMU.
    if (gyro_xy) {
        if (!std::isfinite(gyro_xy[0]) || !std::isfinite(gyro_xy[1])) return false;
        s.gyro_rate(0) = gyro_xy[0];
        s.gyro_rate(1) = gyro_xy[1];
    }
    s.quality = quality;
    filter->setOpticalFlowData(s);
    flow_time = stamp;
    return true;
}
bool ifekf_range(uint64_t stamp, float metres, int8_t quality)
{
    if (!admission(stamp,range_time) || config.source != IFEKF_FLOW ||
        !std::isfinite(metres) || metres <= 0 || quality < -1 || quality > 100) return false;
    estimator::sensor::rangeSample s{stamp,metres,quality};
    filter->setRangeData(s);
    range_time = stamp;
    return true;
}
bool ifekf_motion(uint64_t stamp, bool in_air, bool at_rest)
{
    if (!admission(stamp,motion_time) || (in_air && at_rest)) return false;
    estimator::systemFlagUpdate s{};
    s.time_us = stamp;
    s.at_rest = at_rest;
    s.in_air = in_air;
    filter->setSystemFlagData(s);
    motion_time = stamp;
    return true;
}
bool ifekf_read(ifekf_state_t *out)
{
    if (!filter || !out) return false;
    *out = {};
    out->time_us = imu_time;
    filter->getPosition().copyTo(out->pos);
    filter->getVelocity().copyTo(out->vel);
    filter->getQuaternion().copyTo(out->quat_wxyz);
    filter->get_posNE_reset(out->delta_xy, &out->xy_resets);
    filter->get_posD_reset(&out->delta_z, &out->z_resets);
    filter->get_quat_reset(out->delta_quat, &out->quat_resets);
    out->attitude_valid = filter->attitude_valid();
    out->xy_valid = out->attitude_valid && filter->isLocalHorizontalPositionValid();
    out->z_valid = out->attitude_valid && filter->isLocalVerticalPositionValid();
    out->vz_valid = out->attitude_valid && filter->isLocalVerticalVelocityValid();
    const auto &flags = filter->control_status_flags();
    out->ev_xy = flags.ev_pos; out->ev_vel = flags.ev_vel;
    out->ev_yaw = flags.ev_yaw; out->ev_height = flags.ev_hgt;
    out->flow = flags.opt_flow; out->range_height = flags.rng_hgt;
    out->terrain_valid = filter->isTerrainEstimateValid();
    out->range_terrain = flags.rng_terrain;
    out->hagl = filter->getHagl();
    out->fusion_horizon_us = filter->time_delayed_us();
    filter->getAccelBias().copyTo(out->accel_bias);
    filter->getGyroBias().copyTo(out->gyro_bias);
    if (config.source == IFEKF_FLOW) {
        out->horizontal_fuse_us = filter->aid_src_optical_flow().time_last_fuse;
        out->vertical_fuse_us = filter->aid_src_rng_hgt().time_last_fuse;
    } else {
        out->horizontal_fuse_us = filter->aid_src_ev_pos().time_last_fuse;
        out->vertical_fuse_us = filter->aid_src_ev_hgt().time_last_fuse;
        out->ev_velocity_fuse_us = filter->aid_src_ev_vel().time_last_fuse;
        out->ev_yaw_fuse_us = filter->aid_src_ev_yaw().time_last_fuse;
    }
    return true;
}
