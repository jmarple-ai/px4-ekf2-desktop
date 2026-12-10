#pragma once

#include <ekf.h>
#include <filesystem>
#include <memory>
#include <string_view>
#include <vector>

namespace ekf2_standalone {
enum class ParameterStatus { invalid, unknown, accepted };

class ParameterSet {
public:
    ParameterSet();
    void overlay_ini(const std::filesystem::path &path);
    ParameterStatus set(std::string_view name, double value);
    void apply_to(Ekf &filter) const;

private:
    std::vector<double> values_;
};

std::unique_ptr<Ekf> make_filter(const ParameterSet &parameters);
std::unique_ptr<Ekf> make_filter(const std::filesystem::path &user_ini = {});

inline imuSample imu_from_deltas(uint64_t measurement_us, const Vector3f &delta_angle_rad, float gyro_dt_s,
                                 const Vector3f &delta_velocity_m_s, float accel_dt_s, uint8_t accel_clipping_mask = 0)
{
    imuSample imu{};
    imu.time_us = measurement_us;
    imu.delta_ang = delta_angle_rad;
    imu.delta_ang_dt = gyro_dt_s;
    imu.delta_vel = delta_velocity_m_s;
    imu.delta_vel_dt = accel_dt_s;
    for (unsigned axis = 0; axis < 3; ++axis) {
        imu.delta_vel_clipping[axis] = (accel_clipping_mask & (1u << axis)) != 0;
    }
    return imu;
}

inline imuSample imu_from_rates(uint64_t measurement_us, const Vector3f &gyro_rad_s, float gyro_dt_s,
                                const Vector3f &specific_force_m_s2, float accel_dt_s, uint8_t accel_clipping_mask = 0)
{
    return imu_from_deltas(measurement_us, gyro_rad_s * gyro_dt_s, gyro_dt_s, specific_force_m_s2 * accel_dt_s,
                           accel_dt_s, accel_clipping_mask);
}

struct EstimateSnapshot {
    uint64_t measurement_us, fusion_horizon_us;
    Vector3f position_ned_m, velocity_ned_m_s;
    Quatf attitude_body_frd_to_ned;
    bool tilt_aligned, yaw_aligned, horizontal_position_valid, vertical_position_valid, updated;
    matrix::Eulerf euler_rad() const { return matrix::Eulerf(attitude_body_frd_to_ned); }
};

inline EstimateSnapshot read_estimate(const Ekf &filter, uint64_t measurement_us, bool updated)
{
    const auto &flags = filter.control_status_flags();
    return {measurement_us,
            filter.time_delayed_us(),
            filter.getPosition(),
            filter.getVelocity(),
            filter.getQuaternion(),
            bool(flags.tilt_align),
            bool(flags.yaw_align),
            filter.isLocalHorizontalPositionValid(),
            filter.isLocalVerticalPositionValid(),
            updated};
}
}
