#include "aux_global.h"
#include <cmath>
#include <uORB/PublicationMulti.hpp>

ekf2_global_params_t ekf2_global_params{0, 0.f, .9f, 3.f};
static uint64_t clock_us;
static ekf2_global_sample_t latest;
static estimator_aid_source2d_s aid_status;
static bool pending, have_status;

bool ekf2_global_configure(const ekf2_global_params_t *p)
{
    if (!p || p->control < 0 || p->control > 3 || !std::isfinite(p->delay_ms) ||
        p->delay_ms < 0 || !std::isfinite(p->noise_m) || p->noise_m <= 0 ||
        !std::isfinite(p->gate) || p->gate < 1) return false;
    ekf2_global_params = *p;
    return true;
}
bool ekf2_global_submit(const ekf2_global_sample_t *s)
{
    if (!s || s->timestamp_sample <= latest.timestamp_sample || !std::isfinite(s->lat)
        || !std::isfinite(s->lon) || std::fabs(s->lat) > 90 || std::fabs(s->lon) > 180
        || !std::isfinite(s->alt) || !std::isfinite(s->eph) || s->eph < 0
        || !std::isfinite(s->epv) || s->epv < 0) return false;
    latest = *s;
    pending = true;
    return true;
}
void ekf2_set_clock(uint64_t now) { clock_us = now; }
uint64_t hrt_absolute_time() { return clock_us; }
bool uORB::global_updated() { return pending; }
bool uORB::take_global(vehicle_global_position_s *out)
{
    if (!out || !pending) return false;
    *out = latest;
    pending = false;
    return true;
}
void uORB::publish_global_status(const estimator_aid_source2d_s &status)
{
    aid_status = status;
    have_status = true;
}
bool uORB::get_global_status(estimator_aid_source2d_s &out)
{
    if (!have_status) return false;
    out = aid_status;
    return true;
}
