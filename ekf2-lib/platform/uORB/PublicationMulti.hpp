#pragma once
#include <uORB/Subscription.hpp>
#include <uORB/topics/estimator_aid_source2d.h>
namespace uORB {
void publish_global_status(const estimator_aid_source2d_s &status);
bool get_global_status(estimator_aid_source2d_s &out);
template<class T> class PublicationMulti {
public:
    explicit PublicationMulti(Topic) {}
    void advertise() {}
    void publish(const T &status) { publish_global_status(status); }
};
}
