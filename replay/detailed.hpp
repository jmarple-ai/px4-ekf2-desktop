#pragma once
#include <px4_ekf2/replay_publications.hpp>
#include "topic_archive.hpp"

namespace ekf2_replay {
class DetailedOutput final : public px4_ekf2::ReplaySink {
public:
    explicit DetailedOutput(const std::filesystem::path &output) : archive_(output) {}
    void finish() { archive_.finish(); }

    void publish(const vehicle_attitude_s &msg) override;
    void publish(const vehicle_local_position_s &msg) override;
    void publish(const estimator_status_flags_s &msg) override;
    void publish(const px4_ekf2::vehicle_odometry_s &msg) override;
    void publish(const px4_ekf2::vehicle_global_position_s &msg) override;
    void publish(const px4_ekf2::estimator_sensor_bias_s &msg) override;
    void publish(const px4_ekf2::wind_s &msg) override;
    void publish(const px4_ekf2::estimator_event_flags_s &msg) override;
    void publish(const px4_ekf2::estimator_status_s &msg) override;
    void publish(const char *topic, const px4_ekf2::estimator_innovations_s &msg) override;
    void publish(const px4_ekf2::estimator_states_s &msg) override;
    void publish(const char *topic, const px4_ekf2::estimator_bias_s &msg) override;
    void publish(const px4_ekf2::estimator_bias3d_s &msg) override;
    void publish(const px4_ekf2::estimator_gps_status_s &msg) override;
    void publish(const px4_ekf2::yaw_estimator_status_s &msg) override;
    void publish(const px4_ekf2::vehicle_optical_flow_vel_s &msg) override;
    void publish(const char *topic, const estimator_aid_source1d_s &msg) override;
    void publish(const char *topic, const estimator_aid_source2d_s &msg) override;
    void publish(const char *topic, const estimator_aid_source3d_s &msg) override;

private:
    TopicArchive archive_;
};
} // namespace ekf2_replay
