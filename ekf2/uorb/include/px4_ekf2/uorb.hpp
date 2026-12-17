#pragma once
#include <cstdint>
#include <uORB/topics/estimator_status_flags.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_local_position.h>

class Ekf;
namespace px4_ekf2 {
// Called synchronously. Copy a message only when it must outlive the callback.
class UorbSink {
public:
    virtual ~UorbSink() = default;
    virtual void publish(const vehicle_attitude_s &) {}
    virtual void publish(const vehicle_local_position_s &) {}
    virtual void publish(const estimator_status_flags_s &) {}
};

class UorbPublisher {
public:
    UorbPublisher(Ekf &filter, UorbSink &sink)
        : _ekf(filter), _attitude_pub(sink), _local_position_pub(sink), _estimator_status_flags_pub(sink) {}
    // Call after setIMUData(). Use the IMU measurement timestamp in microseconds.
    void PublishAttitude(const uint64_t &timestamp);
    // Call after a successful update(). Status publication follows PX4's change/heartbeat policy.
    void PublishLocalPosition(const uint64_t &timestamp);
    void PublishStatusFlags(const uint64_t &timestamp);
private:
    Ekf &_ekf;
    UorbSink &_attitude_pub, &_local_position_pub, &_estimator_status_flags_pub;
    static constexpr bool _replay_mode = true;
    uint64_t _last_status_flags_publish{}, _filter_control_status{};
    uint32_t _filter_fault_status{}, _innov_check_fail_status{};
    uint32_t _filter_control_status_changes{}, _filter_fault_status_changes{}, _innov_check_fail_status_changes{};
};
} // namespace px4_ekf2
