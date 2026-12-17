#pragma once
#include "replay_topics.hpp"
#include <ekf.h>
#include <px4_ekf2/uorb.hpp>

namespace px4_ekf2 {
// A single message type can serve multiple topic names. The callback receives the name in that case.
struct ReplaySink : UorbSink {
    using UorbSink::publish;
    virtual void publish(const vehicle_odometry_s &) {}
    virtual void publish(const vehicle_global_position_s &) {}
    virtual void publish(const estimator_sensor_bias_s &) {}
    virtual void publish(const wind_s &) {}
    virtual void publish(const estimator_event_flags_s &) {}
    virtual void publish(const estimator_status_s &) {}
    virtual void publish(const char *, const estimator_innovations_s &) {}
    virtual void publish(const estimator_states_s &) {}
    virtual void publish(const char *, const estimator_bias_s &) {}
    virtual void publish(const estimator_bias3d_s &) {}
    virtual void publish(const estimator_gps_status_s &) {}
    virtual void publish(const yaw_estimator_status_s &) {}
    virtual void publish(const vehicle_optical_flow_vel_s &) {}
    virtual void publish(const char *, const estimator_aid_source1d_s &) {}
    virtual void publish(const char *, const estimator_aid_source2d_s &) {}
    virtual void publish(const char *, const estimator_aid_source3d_s &) {}
};

// Use one publisher per filter. Call PublishAttitude after setIMUData and PublishUpdate only after a successful update.
class ReplayPublisher {
public:
    ReplayPublisher(Ekf &filter, ReplaySink &sink) : _ekf(filter), _sink(sink), _base(filter, sink) {}
    void PublishAttitude(uint64_t timestamp) { _base.PublishAttitude(timestamp); }
    void PublishUpdate(uint64_t timestamp);

private:
    Ekf &_ekf;
    ReplaySink &_sink;
    UorbPublisher _base;
    uint64_t _last_sensor_bias_published{}, _last_gps_status_published{}, _optical_flow_vel_pub_last{};
    Vector3f _last_gyro_bias_published{}, _last_accel_bias_published{}, _last_mag_bias_published{};
    Vector3f _last_ev_bias_published{};
    float _last_baro_bias_published{}, _last_gnss_hgt_bias_published{};
    uint32_t _filter_information_event_changes{};
    estimator_event_flags_s _last_event{};
    struct {
        uint64_t airspeed{};
        uint64_t sideslip{};
        uint64_t baro_hgt{};
        uint64_t drag{};
        uint64_t rng_hgt{};
        uint64_t fake_pos{};
        uint64_t fake_hgt{};
        uint64_t ev_hgt{};
        uint64_t ev_pos{};
        uint64_t ev_vel{};
        uint64_t ev_yaw{};
        uint64_t gnss_hgt{};
        uint64_t gnss_pos{};
        uint64_t gnss_vel{};
        uint64_t gnss_yaw{};
        uint64_t mag{};
        uint64_t gravity{};
        uint64_t aux_vel{};
        uint64_t optical_flow{};
    } _last_aid;

    void PublishOdometry(uint64_t timestamp);
    void PublishGlobalPosition(uint64_t timestamp);
    void PublishSensorBias(uint64_t timestamp);
    void PublishWindEstimate(uint64_t timestamp);
    void PublishEventFlags(uint64_t timestamp);
    void PublishStatus(uint64_t timestamp);
    void PublishAidSourceStatus(uint64_t timestamp);
    void PublishInnovations(uint64_t timestamp);
    void PublishStates(uint64_t timestamp);
    void PublishBaroBias(uint64_t timestamp);
    void PublishEvPosBias(uint64_t timestamp);
    void PublishGnssHgtBias(uint64_t timestamp);
    void PublishGpsStatus(uint64_t timestamp);
    void PublishYawEstimatorStatus(uint64_t timestamp);
    void PublishOpticalFlowVel(uint64_t timestamp);
};
} // namespace px4_ekf2
