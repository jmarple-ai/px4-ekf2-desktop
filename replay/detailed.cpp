#include "detailed.hpp"
#include <charconv>
#include <string_view>
#include <stdexcept>

namespace ekf2_replay {
namespace {
// One declaration writes both the header and its data, in PX4 field order.
class Row {
public:
    Row(TopicArchive &archive, const std::string &topic, uint64_t time, uint64_t sample)
        : out_(archive.file(topic + ".csv", first_))
    {
        field("timestamp", time);
        field("timestamp_sample", sample);
    }

    template <typename T> void field(std::string_view key, T value)
    {
        if (first_) {
            header_ += key;
            header_ += ',';
        }
        char buffer[48];
        const auto result = std::to_chars(buffer, buffer + sizeof(buffer), +value);
        if (result.ec != std::errc{}) {
            throw std::runtime_error("Cannot format " + std::string(key));
        }
        values_.append(buffer, result.ptr);
        values_ += ',';
    }

    template <typename T, size_t N> void array(const std::string &key, const T (&values)[N])
    {
        for (size_t i = 0; i < N; ++i) {
            field(first_ ? key + "[" + std::to_string(i) + "]" : "", values[i]);
        }
    }

    void write()
    {
        if (first_) {
            header_.back() = '\n';
            out_ << header_;
        }
        values_.back() = '\n';
        out_ << values_;
    }

private:
    bool first_{};
    std::ostream &out_;
    std::string header_, values_;
};

} // namespace

// PX4 v1.17.0 field order. The sink only serializes messages, never reads the filter.
#define FIELD(member) row.field(#member, msg.member)
#define ARRAY(member) row.array(#member, msg.member)

void DetailedOutput::publish(const vehicle_attitude_s &msg)
{
    Row row(archive_, "vehicle_attitude", msg.timestamp, msg.timestamp_sample);
    ARRAY(q);
    ARRAY(delta_q_reset);
    FIELD(quat_reset_counter);
    row.write();
}

void DetailedOutput::publish(const vehicle_local_position_s &msg)
{
    Row row(archive_, "vehicle_local_position", msg.timestamp, msg.timestamp_sample);
    FIELD(ref_timestamp);
    FIELD(ref_lat);
    FIELD(ref_lon);
    FIELD(x);
    FIELD(y);
    FIELD(z);
    ARRAY(delta_xy);
    FIELD(delta_z);
    FIELD(vx);
    FIELD(vy);
    FIELD(vz);
    FIELD(z_deriv);
    ARRAY(delta_vxy);
    FIELD(delta_vz);
    FIELD(ax);
    FIELD(ay);
    FIELD(az);
    FIELD(heading);
    FIELD(heading_var);
    FIELD(unaided_heading);
    FIELD(delta_heading);
    FIELD(tilt_var);
    FIELD(ref_alt);
    FIELD(dist_bottom);
    FIELD(dist_bottom_var);
    FIELD(delta_dist_bottom);
    FIELD(eph);
    FIELD(epv);
    FIELD(evh);
    FIELD(evv);
    FIELD(vxy_max);
    FIELD(vz_max);
    FIELD(hagl_min);
    FIELD(hagl_max_z);
    FIELD(hagl_max_xy);
    FIELD(xy_valid);
    FIELD(z_valid);
    FIELD(v_xy_valid);
    FIELD(v_z_valid);
    FIELD(xy_reset_counter);
    FIELD(z_reset_counter);
    FIELD(vxy_reset_counter);
    FIELD(vz_reset_counter);
    FIELD(heading_reset_counter);
    FIELD(heading_good_for_control);
    FIELD(xy_global);
    FIELD(z_global);
    FIELD(dist_bottom_valid);
    FIELD(dist_bottom_reset_counter);
    FIELD(dist_bottom_sensor_bitfield);
    FIELD(dead_reckoning);
    row.write();
}

void DetailedOutput::publish(const estimator_status_flags_s &msg)
{
    Row row(archive_, "estimator_status_flags", msg.timestamp, msg.timestamp_sample);
    FIELD(control_status_changes);
    FIELD(fault_status_changes);
    FIELD(innovation_fault_status_changes);
    FIELD(cs_tilt_align);
    FIELD(cs_yaw_align);
    FIELD(cs_gnss_pos);
    FIELD(cs_opt_flow);
    FIELD(cs_mag_hdg);
    FIELD(cs_mag_3d);
    FIELD(cs_mag_dec);
    FIELD(cs_in_air);
    FIELD(cs_wind);
    FIELD(cs_baro_hgt);
    FIELD(cs_rng_hgt);
    FIELD(cs_gps_hgt);
    FIELD(cs_ev_pos);
    FIELD(cs_ev_yaw);
    FIELD(cs_ev_hgt);
    FIELD(cs_fuse_beta);
    FIELD(cs_mag_field_disturbed);
    FIELD(cs_fixed_wing);
    FIELD(cs_mag_fault);
    FIELD(cs_fuse_aspd);
    FIELD(cs_gnd_effect);
    FIELD(cs_rng_stuck);
    FIELD(cs_gnss_yaw);
    FIELD(cs_mag_aligned_in_flight);
    FIELD(cs_ev_vel);
    FIELD(cs_synthetic_mag_z);
    FIELD(cs_vehicle_at_rest);
    FIELD(cs_gnss_yaw_fault);
    FIELD(cs_rng_fault);
    FIELD(cs_inertial_dead_reckoning);
    FIELD(cs_wind_dead_reckoning);
    FIELD(cs_rng_kin_consistent);
    FIELD(cs_fake_pos);
    FIELD(cs_fake_hgt);
    FIELD(cs_gravity_vector);
    FIELD(cs_mag);
    FIELD(cs_ev_yaw_fault);
    FIELD(cs_mag_heading_consistent);
    FIELD(cs_aux_gpos);
    FIELD(cs_rng_terrain);
    FIELD(cs_opt_flow_terrain);
    FIELD(cs_valid_fake_pos);
    FIELD(cs_constant_pos);
    FIELD(cs_baro_fault);
    FIELD(cs_gnss_vel);
    FIELD(cs_gnss_fault);
    FIELD(cs_yaw_manual);
    FIELD(cs_gnss_hgt_fault);
    FIELD(fs_bad_mag_x);
    FIELD(fs_bad_mag_y);
    FIELD(fs_bad_mag_z);
    FIELD(fs_bad_hdg);
    FIELD(fs_bad_mag_decl);
    FIELD(fs_bad_airspeed);
    FIELD(fs_bad_sideslip);
    FIELD(fs_bad_optflow_x);
    FIELD(fs_bad_optflow_y);
    FIELD(fs_bad_acc_vertical);
    FIELD(fs_bad_acc_clipping);
    FIELD(reject_hor_vel);
    FIELD(reject_ver_vel);
    FIELD(reject_hor_pos);
    FIELD(reject_ver_pos);
    FIELD(reject_yaw);
    FIELD(reject_airspeed);
    FIELD(reject_sideslip);
    FIELD(reject_hagl);
    FIELD(reject_optflow_x);
    FIELD(reject_optflow_y);
    row.write();
}

void DetailedOutput::publish(const px4_ekf2::vehicle_odometry_s &msg)
{
    Row row(archive_, "vehicle_odometry", msg.timestamp, msg.timestamp_sample);
    ARRAY(position);
    ARRAY(q);
    ARRAY(velocity);
    ARRAY(angular_velocity);
    ARRAY(position_variance);
    ARRAY(orientation_variance);
    ARRAY(velocity_variance);
    FIELD(pose_frame);
    FIELD(velocity_frame);
    FIELD(reset_counter);
    FIELD(quality);
    row.write();
}

void DetailedOutput::publish(const px4_ekf2::vehicle_global_position_s &msg)
{
    Row row(archive_, "vehicle_global_position", msg.timestamp, msg.timestamp_sample);
    FIELD(lat);
    FIELD(lon);
    FIELD(alt);
    FIELD(delta_alt);
    FIELD(delta_terrain);
    FIELD(eph);
    FIELD(epv);
    FIELD(terrain_alt);
    FIELD(lat_lon_valid);
    FIELD(alt_valid);
    FIELD(lat_lon_reset_counter);
    FIELD(alt_reset_counter);
    FIELD(terrain_reset_counter);
    FIELD(terrain_alt_valid);
    FIELD(dead_reckoning);
    row.write();
}

void DetailedOutput::publish(const px4_ekf2::estimator_sensor_bias_s &msg)
{
    Row row(archive_, "estimator_sensor_bias", msg.timestamp, msg.timestamp_sample);
    ARRAY(gyro_bias);
    FIELD(gyro_bias_limit);
    ARRAY(gyro_bias_variance);
    ARRAY(accel_bias);
    FIELD(accel_bias_limit);
    ARRAY(accel_bias_variance);
    ARRAY(mag_bias);
    FIELD(mag_bias_limit);
    ARRAY(mag_bias_variance);
    FIELD(gyro_bias_valid);
    FIELD(accel_bias_valid);
    FIELD(mag_bias_valid);
    row.write();
}

void DetailedOutput::publish(const px4_ekf2::wind_s &msg)
{
    Row row(archive_, "wind", msg.timestamp, msg.timestamp_sample);
    FIELD(windspeed_north);
    FIELD(windspeed_east);
    FIELD(variance_north);
    FIELD(variance_east);
    FIELD(tas_innov);
    FIELD(tas_innov_var);
    FIELD(beta_innov);
    FIELD(beta_innov_var);
    row.write();
}

void DetailedOutput::publish(const px4_ekf2::estimator_event_flags_s &msg)
{
    Row row(archive_, "estimator_event_flags", msg.timestamp, msg.timestamp_sample);
    FIELD(information_event_changes);
    FIELD(gps_checks_passed);
    FIELD(reset_vel_to_gps);
    FIELD(reset_vel_to_flow);
    FIELD(reset_vel_to_vision);
    FIELD(reset_vel_to_zero);
    FIELD(reset_pos_to_last_known);
    FIELD(reset_pos_to_gps);
    FIELD(reset_pos_to_vision);
    FIELD(starting_gps_fusion);
    FIELD(starting_vision_pos_fusion);
    FIELD(starting_vision_vel_fusion);
    FIELD(starting_vision_yaw_fusion);
    FIELD(yaw_aligned_to_imu_gps);
    FIELD(reset_hgt_to_baro);
    FIELD(reset_hgt_to_gps);
    FIELD(reset_hgt_to_rng);
    FIELD(reset_hgt_to_ev);
    row.write();
}

void DetailedOutput::publish(const px4_ekf2::estimator_status_s &msg)
{
    Row row(archive_, "estimator_status", msg.timestamp, msg.timestamp_sample);
    FIELD(control_mode_flags);
    ARRAY(output_tracking_error);
    FIELD(filter_fault_flags);
    FIELD(pos_horiz_accuracy);
    FIELD(pos_vert_accuracy);
    FIELD(hdg_test_ratio);
    FIELD(vel_test_ratio);
    FIELD(pos_test_ratio);
    FIELD(hgt_test_ratio);
    FIELD(tas_test_ratio);
    FIELD(hagl_test_ratio);
    FIELD(beta_test_ratio);
    FIELD(mag_inclination_deg);
    FIELD(mag_inclination_ref_deg);
    FIELD(mag_strength_gs);
    FIELD(mag_strength_ref_gs);
    FIELD(gps_check_fail_flags);
    FIELD(solution_status_flags);
    FIELD(reset_count_vel_ne);
    FIELD(reset_count_vel_d);
    FIELD(reset_count_pos_ne);
    FIELD(reset_count_pod_d);
    FIELD(reset_count_quat);
    FIELD(pre_flt_fail_innov_heading);
    FIELD(pre_flt_fail_innov_height);
    FIELD(pre_flt_fail_innov_pos_horiz);
    FIELD(pre_flt_fail_innov_vel_horiz);
    FIELD(pre_flt_fail_innov_vel_vert);
    FIELD(pre_flt_fail_mag_field_disturbed);
    row.write();
}

void DetailedOutput::publish(const char *topic, const px4_ekf2::estimator_innovations_s &msg)
{
    Row row(archive_, topic, msg.timestamp, msg.timestamp_sample);
    ARRAY(gps_hvel);
    FIELD(gps_vvel);
    ARRAY(gps_hpos);
    FIELD(gps_vpos);
    ARRAY(ev_hvel);
    FIELD(ev_vvel);
    ARRAY(ev_hpos);
    FIELD(ev_vpos);
    FIELD(rng_vpos);
    FIELD(baro_vpos);
    ARRAY(aux_hvel);
    ARRAY(flow);
    FIELD(heading);
    ARRAY(mag_field);
    ARRAY(gravity);
    ARRAY(drag);
    FIELD(airspeed);
    FIELD(beta);
    FIELD(hagl);
    FIELD(hagl_rate);
    row.write();
}

void DetailedOutput::publish(const px4_ekf2::estimator_states_s &msg)
{
    Row row(archive_, "estimator_states", msg.timestamp, msg.timestamp_sample);
    ARRAY(states);
    ARRAY(covariances);
    FIELD(n_states);
    row.write();
}

void DetailedOutput::publish(const char *topic, const px4_ekf2::estimator_bias_s &msg)
{
    Row row(archive_, topic, msg.timestamp, msg.timestamp_sample);
    FIELD(bias);
    FIELD(bias_var);
    FIELD(innov);
    FIELD(innov_var);
    FIELD(innov_test_ratio);
    row.write();
}

void DetailedOutput::publish(const px4_ekf2::estimator_bias3d_s &msg)
{
    Row row(archive_, "estimator_ev_pos_bias", msg.timestamp, msg.timestamp_sample);
    ARRAY(bias);
    ARRAY(bias_var);
    ARRAY(innov);
    ARRAY(innov_var);
    ARRAY(innov_test_ratio);
    row.write();
}

void DetailedOutput::publish(const px4_ekf2::estimator_gps_status_s &msg)
{
    Row row(archive_, "estimator_gps_status", msg.timestamp, msg.timestamp_sample);
    FIELD(position_drift_rate_horizontal_m_s);
    FIELD(position_drift_rate_vertical_m_s);
    FIELD(filtered_horizontal_speed_m_s);
    FIELD(checks_passed);
    FIELD(check_fail_gps_fix);
    FIELD(check_fail_min_sat_count);
    FIELD(check_fail_max_pdop);
    FIELD(check_fail_max_horz_err);
    FIELD(check_fail_max_vert_err);
    FIELD(check_fail_max_spd_err);
    FIELD(check_fail_max_horz_drift);
    FIELD(check_fail_max_vert_drift);
    FIELD(check_fail_max_horz_spd_err);
    FIELD(check_fail_max_vert_spd_err);
    FIELD(check_fail_spoofed_gps);
    row.write();
}

void DetailedOutput::publish(const px4_ekf2::yaw_estimator_status_s &msg)
{
    Row row(archive_, "yaw_estimator_status", msg.timestamp, msg.timestamp_sample);
    FIELD(yaw_composite);
    FIELD(yaw_variance);
    ARRAY(yaw);
    ARRAY(innov_vn);
    ARRAY(innov_ve);
    ARRAY(weight);
    FIELD(yaw_composite_valid);
    row.write();
}

void DetailedOutput::publish(const px4_ekf2::vehicle_optical_flow_vel_s &msg)
{
    Row row(archive_, "estimator_optical_flow_vel", msg.timestamp, msg.timestamp_sample);
    ARRAY(vel_body);
    ARRAY(vel_ne);
    ARRAY(vel_body_filtered);
    ARRAY(vel_ne_filtered);
    ARRAY(flow_rate_uncompensated);
    ARRAY(flow_rate_compensated);
    ARRAY(gyro_rate);
    ARRAY(gyro_bias);
    ARRAY(ref_gyro);
    row.write();
}

void DetailedOutput::publish(const char *topic, const estimator_aid_source1d_s &msg)
{
    Row row(archive_, topic, msg.timestamp, msg.timestamp_sample);
    FIELD(time_last_fuse);
    FIELD(device_id);
    FIELD(observation);
    FIELD(observation_variance);
    FIELD(innovation);
    FIELD(innovation_filtered);
    FIELD(innovation_variance);
    FIELD(test_ratio);
    FIELD(test_ratio_filtered);
    FIELD(estimator_instance);
    FIELD(innovation_rejected);
    FIELD(fused);
    row.write();
}

void DetailedOutput::publish(const char *topic, const estimator_aid_source2d_s &msg)
{
    Row row(archive_, topic, msg.timestamp, msg.timestamp_sample);
    FIELD(time_last_fuse);
    ARRAY(observation);
    FIELD(device_id);
    ARRAY(observation_variance);
    ARRAY(innovation);
    ARRAY(innovation_filtered);
    ARRAY(innovation_variance);
    ARRAY(test_ratio);
    ARRAY(test_ratio_filtered);
    FIELD(estimator_instance);
    FIELD(innovation_rejected);
    FIELD(fused);
    row.write();
}

void DetailedOutput::publish(const char *topic, const estimator_aid_source3d_s &msg)
{
    Row row(archive_, topic, msg.timestamp, msg.timestamp_sample);
    FIELD(time_last_fuse);
    FIELD(device_id);
    ARRAY(observation);
    ARRAY(observation_variance);
    ARRAY(innovation);
    ARRAY(innovation_filtered);
    ARRAY(innovation_variance);
    ARRAY(test_ratio);
    ARRAY(test_ratio_filtered);
    FIELD(estimator_instance);
    FIELD(innovation_rejected);
    FIELD(fused);
    row.write();
}

#undef ARRAY
#undef FIELD
} // namespace ekf2_replay
