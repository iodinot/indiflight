#pragma once
#include <uORB/topics/vehicle_global_position.h>
namespace uORB {
enum class Topic { aux_global_position, estimator_aid_src_aux_global_position };
bool global_updated();
bool take_global(vehicle_global_position_s *out);
class Subscription {
public:
    explicit Subscription(Topic) {}
    bool updated() const { return global_updated(); }
    bool copy(vehicle_global_position_s *out) { return take_global(out); }
};
}
#define ORB_ID(name) uORB::Topic::name
