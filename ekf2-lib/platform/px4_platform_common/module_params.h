#pragma once
#include "aux_global.h"
extern ekf2_global_params_t ekf2_global_params;
uint64_t hrt_absolute_time();
class ModuleParams {
protected:
    explicit ModuleParams(void *) {}
    void updateParams() {} // Parameters below read the current values directly.
};

namespace px4 { namespace params {
enum Id { EKF2_AGP_CTRL, EKF2_AGP_DELAY, EKF2_AGP_NOISE, EKF2_AGP_GATE };
} }

template<px4::params::Id I> struct ParamFloat {
    float get() const {
        static_assert(I == px4::params::EKF2_AGP_DELAY || I == px4::params::EKF2_AGP_NOISE
                      || I == px4::params::EKF2_AGP_GATE);
        if constexpr (I == px4::params::EKF2_AGP_DELAY) return ekf2_global_params.delay_ms;
        if constexpr (I == px4::params::EKF2_AGP_NOISE) return ekf2_global_params.noise_m;
        return ekf2_global_params.gate;
    }
};
template<px4::params::Id I> struct ParamInt {
    int get() const {
        static_assert(I == px4::params::EKF2_AGP_CTRL);
        return ekf2_global_params.control;
    }
};
#define EKF2_PARAM_TYPE(...) __VA_ARGS__
#define EKF2_PARAM_FIELD(x) EKF2_PARAM_TYPE x;
#define DEFINE_PARAMETERS(a,b,c,d) EKF2_PARAM_FIELD(a) EKF2_PARAM_FIELD(b) EKF2_PARAM_FIELD(c) EKF2_PARAM_FIELD(d)
