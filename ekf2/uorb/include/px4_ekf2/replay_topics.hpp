/****************************************************************************
 *
 *   Copyright (c) 2015-2023 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

// Host-only field declarations from PX4 v1.17.0 generated topic headers.
// Only the fields available to this single replay instance are carried.
// These objects are accessed by name and are never serialized as raw bytes.
#pragma once
#include <cstdint>

namespace px4_ekf2 {
struct vehicle_odometry_s {
    static constexpr uint8_t POSE_FRAME_NED = 1;
    static constexpr uint8_t VELOCITY_FRAME_NED = 1;
    uint64_t timestamp;
    uint64_t timestamp_sample;
    float position[3];
    float q[4];
    float velocity[3];
    float angular_velocity[3];
    float position_variance[3];
    float orientation_variance[3];
    float velocity_variance[3];
    uint8_t pose_frame;
    uint8_t velocity_frame;
    uint8_t reset_counter;
    int8_t quality;
};

struct vehicle_global_position_s {
    uint64_t timestamp;
    uint64_t timestamp_sample;
    double lat;
    double lon;
    float alt;
    float delta_alt;
    float delta_terrain;
    float eph;
    float epv;
    float terrain_alt;
    bool lat_lon_valid;
    bool alt_valid;
    uint8_t lat_lon_reset_counter;
    uint8_t alt_reset_counter;
    uint8_t terrain_reset_counter;
    bool terrain_alt_valid;
    bool dead_reckoning;
};

struct estimator_sensor_bias_s {
    uint64_t timestamp;
    uint64_t timestamp_sample;
    float gyro_bias[3];
    float gyro_bias_limit;
    float gyro_bias_variance[3];
    float accel_bias[3];
    float accel_bias_limit;
    float accel_bias_variance[3];
    float mag_bias[3];
    float mag_bias_limit;
    float mag_bias_variance[3];
    bool gyro_bias_valid;
    bool accel_bias_valid;
    bool mag_bias_valid;
};

struct wind_s {
    uint64_t timestamp;
    uint64_t timestamp_sample;
    float windspeed_north;
    float windspeed_east;
    float variance_north;
    float variance_east;
    float tas_innov;
    float tas_innov_var;
    float beta_innov;
    float beta_innov_var;
};

struct estimator_event_flags_s {
    uint64_t timestamp;
    uint64_t timestamp_sample;
    uint32_t information_event_changes;
    bool gps_checks_passed;
    bool reset_vel_to_gps;
    bool reset_vel_to_flow;
    bool reset_vel_to_vision;
    bool reset_vel_to_zero;
    bool reset_pos_to_last_known;
    bool reset_pos_to_gps;
    bool reset_pos_to_vision;
    bool starting_gps_fusion;
    bool starting_vision_pos_fusion;
    bool starting_vision_vel_fusion;
    bool starting_vision_yaw_fusion;
    bool yaw_aligned_to_imu_gps;
    bool reset_hgt_to_baro;
    bool reset_hgt_to_gps;
    bool reset_hgt_to_rng;
    bool reset_hgt_to_ev;
};

struct estimator_status_s {
    uint64_t timestamp;
    uint64_t timestamp_sample;
    uint64_t control_mode_flags;
    float output_tracking_error[3];
    uint32_t filter_fault_flags;
    float pos_horiz_accuracy;
    float pos_vert_accuracy;
    float hdg_test_ratio;
    float vel_test_ratio;
    float pos_test_ratio;
    float hgt_test_ratio;
    float tas_test_ratio;
    float hagl_test_ratio;
    float beta_test_ratio;
    float mag_inclination_deg;
    float mag_inclination_ref_deg;
    float mag_strength_gs;
    float mag_strength_ref_gs;
    uint16_t gps_check_fail_flags;
    uint16_t solution_status_flags;
    uint8_t reset_count_vel_ne;
    uint8_t reset_count_vel_d;
    uint8_t reset_count_pos_ne;
    uint8_t reset_count_pod_d;
    uint8_t reset_count_quat;
    bool pre_flt_fail_innov_heading;
    bool pre_flt_fail_innov_height;
    bool pre_flt_fail_innov_pos_horiz;
    bool pre_flt_fail_innov_vel_horiz;
    bool pre_flt_fail_innov_vel_vert;
    bool pre_flt_fail_mag_field_disturbed;
};

struct estimator_innovations_s {
    uint64_t timestamp;
    uint64_t timestamp_sample;
    float gps_hvel[2];
    float gps_vvel;
    float gps_hpos[2];
    float gps_vpos;
    float ev_hvel[2];
    float ev_vvel;
    float ev_hpos[2];
    float ev_vpos;
    float rng_vpos;
    float baro_vpos;
    float aux_hvel[2];
    float flow[2];
    float heading;
    float mag_field[3];
    float gravity[3];
    float drag[2];
    float airspeed;
    float beta;
    float hagl;
    float hagl_rate;
};

struct estimator_states_s {
    uint64_t timestamp;
    uint64_t timestamp_sample;
    float states[25];
    float covariances[24];
    uint8_t n_states;
};

struct estimator_bias_s {
    uint64_t timestamp;
    uint64_t timestamp_sample;
    float bias;
    float bias_var;
    float innov;
    float innov_var;
    float innov_test_ratio;
};

struct estimator_bias3d_s {
    uint64_t timestamp;
    uint64_t timestamp_sample;
    float bias[3];
    float bias_var[3];
    float innov[3];
    float innov_var[3];
    float innov_test_ratio[3];
};

struct estimator_gps_status_s {
    uint64_t timestamp;
    uint64_t timestamp_sample;
    float position_drift_rate_horizontal_m_s;
    float position_drift_rate_vertical_m_s;
    float filtered_horizontal_speed_m_s;
    bool checks_passed;
    bool check_fail_gps_fix;
    bool check_fail_min_sat_count;
    bool check_fail_max_pdop;
    bool check_fail_max_horz_err;
    bool check_fail_max_vert_err;
    bool check_fail_max_spd_err;
    bool check_fail_max_horz_drift;
    bool check_fail_max_vert_drift;
    bool check_fail_max_horz_spd_err;
    bool check_fail_max_vert_spd_err;
    bool check_fail_spoofed_gps;
};

struct yaw_estimator_status_s {
    uint64_t timestamp;
    uint64_t timestamp_sample;
    float yaw_composite;
    float yaw_variance;
    float yaw[5];
    float innov_vn[5];
    float innov_ve[5];
    float weight[5];
    bool yaw_composite_valid;
};

struct vehicle_optical_flow_vel_s {
    uint64_t timestamp;
    uint64_t timestamp_sample;
    float vel_body[2];
    float vel_ne[2];
    float vel_body_filtered[2];
    float vel_ne_filtered[2];
    float flow_rate_uncompensated[2];
    float flow_rate_compensated[2];
    float gyro_rate[3];
    float gyro_bias[3];
    float ref_gyro[3];
};

} // namespace px4_ekf2
