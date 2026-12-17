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

// PX4 v1.17.0 EKF2.cpp publication path, adapted to a single desktop filter.
// Use replay time. The normalized input has no device selection, calibration
// history or ellipsoid separation. Do not manufacture these firmware fields.
#include <px4_ekf2/replay_publications.hpp>

namespace px4_ekf2 {
void ReplayPublisher::PublishUpdate(uint64_t timestamp)
{
    _base.PublishLocalPosition(timestamp);
    PublishOdometry(timestamp);
    PublishGlobalPosition(timestamp);
    PublishSensorBias(timestamp);
    PublishWindEstimate(timestamp);
    PublishEventFlags(timestamp);
    PublishStatus(timestamp);
    _base.PublishStatusFlags(timestamp);
    PublishAidSourceStatus(timestamp);
    PublishInnovations(timestamp);
    PublishStates(timestamp);
    PublishBaroBias(timestamp);
    PublishEvPosBias(timestamp);
    PublishGnssHgtBias(timestamp);
    PublishGpsStatus(timestamp);
    PublishYawEstimatorStatus(timestamp);
    PublishOpticalFlowVel(timestamp);
}

static estimator_bias_s bias_message(const BiasEstimator::status &s, uint64_t sample, uint64_t timestamp)
{
    estimator_bias_s bias{};
    bias.timestamp = timestamp;
    bias.timestamp_sample = sample;
    bias.bias = s.bias;
    bias.bias_var = s.bias_var;
    bias.innov = s.innov;
    bias.innov_var = s.innov_var;
    bias.innov_test_ratio = s.innov_test_ratio;
    return bias;
}

void ReplayPublisher::PublishOdometry(uint64_t timestamp)
{
    // generate vehicle odometry data
    vehicle_odometry_s odom{};
    odom.timestamp_sample = timestamp;

    // position
    odom.pose_frame = vehicle_odometry_s::POSE_FRAME_NED;
    _ekf.getPosition().copyTo(odom.position);

    // orientation quaternion
    _ekf.getQuaternion().copyTo(odom.q);

    // velocity
    odom.velocity_frame = vehicle_odometry_s::VELOCITY_FRAME_NED;
    _ekf.getVelocity().copyTo(odom.velocity);

    // angular_velocity
    _ekf.getAngularVelocityAndResetAccumulator().copyTo(odom.angular_velocity);

    // velocity covariances
    _ekf.getVelocityVariance().copyTo(odom.velocity_variance);

    // position covariances
    _ekf.getPositionVariance().copyTo(odom.position_variance);

    // orientation covariance
    _ekf.getRotVarBody().copyTo(odom.orientation_variance);

    odom.reset_counter = _ekf.get_quat_reset_count() + _ekf.get_velNE_reset_count() + _ekf.get_velD_reset_count() +
                         _ekf.get_posNE_reset_count() + _ekf.get_posD_reset_count();

    odom.quality = 0;

    // publish vehicle odometry data
    odom.timestamp = timestamp;
    _sink.publish(odom);
}

void ReplayPublisher::PublishGlobalPosition(uint64_t timestamp)
{
    if (_ekf.global_origin_valid() && _ekf.control_status().flags.yaw_align) {
        // generate and publish global position data
        vehicle_global_position_s global_pos{};
        global_pos.timestamp_sample = timestamp;

        // Position GPS / WGS84 frame
        const LatLonAlt lla = _ekf.getLatLonAlt();
        global_pos.lat = lla.latitude_deg();
        global_pos.lon = lla.longitude_deg();
        global_pos.lat_lon_valid = _ekf.isGlobalHorizontalPositionValid();

        global_pos.alt = lla.altitude();
        global_pos.alt_valid = _ekf.isGlobalVerticalPositionValid();

        // global altitude has opposite sign of local down position
        float delta_z = 0.f;
        uint8_t z_reset_counter = 0;
        _ekf.get_posD_reset(&delta_z, &z_reset_counter);
        global_pos.delta_alt = -delta_z;
        global_pos.alt_reset_counter = z_reset_counter;

        float delta_xy[2]{};
        uint8_t xy_reset_counter = 0;
        _ekf.get_posNE_reset(delta_xy, &xy_reset_counter);
        global_pos.lat_lon_reset_counter = xy_reset_counter;

        _ekf.get_ekf_gpos_accuracy(&global_pos.eph, &global_pos.epv);

        // Terrain altitude in m, WGS84
        global_pos.terrain_alt = _ekf.getEkfGlobalOriginAltitude() - _ekf.getTerrainVertPos();
        global_pos.terrain_alt_valid = _ekf.isTerrainEstimateValid();

        float delta_hagl = 0.f;
        _ekf.get_hagl_reset(&delta_hagl, &global_pos.terrain_reset_counter);
        global_pos.delta_terrain = -delta_z;

        global_pos.dead_reckoning =
            _ekf.control_status_flags().inertial_dead_reckoning || _ekf.control_status_flags().wind_dead_reckoning;

        global_pos.timestamp = timestamp;
        _sink.publish(global_pos);
    }
}

void ReplayPublisher::PublishSensorBias(uint64_t timestamp)
{
    // estimator_sensor_bias
    const Vector3f gyro_bias{_ekf.getGyroBias()};
    const Vector3f accel_bias{_ekf.getAccelBias()};

    const Vector3f mag_bias{_ekf.getMagBias()};

    // publish at ~1 Hz, or sooner if there's a change
    if ((gyro_bias - _last_gyro_bias_published).longerThan(0.001f) ||
        (accel_bias - _last_accel_bias_published).longerThan(0.001f) ||
        (mag_bias - _last_mag_bias_published).longerThan(0.001f) ||
        (timestamp >= _last_sensor_bias_published + 1'000'000)) {

        estimator_sensor_bias_s bias{};
        bias.timestamp_sample = _ekf.time_delayed_us();

        // Bias estimates are available directly, without firmware device metadata.

        {
            const Vector3f bias_var{_ekf.getGyroBiasVariance()};

            gyro_bias.copyTo(bias.gyro_bias);
            bias.gyro_bias_limit = _ekf.getGyroBiasLimit();
            bias_var.copyTo(bias.gyro_bias_variance);
            bias.gyro_bias_valid = bias_var.longerThan(0.f) && !bias_var.longerThan(0.1f);

            _last_gyro_bias_published = gyro_bias;
        }

        {
            const Vector3f bias_var{_ekf.getAccelBiasVariance()};

            accel_bias.copyTo(bias.accel_bias);
            bias.accel_bias_limit = _ekf.getAccelBiasLimit();
            bias_var.copyTo(bias.accel_bias_variance);
            bias.accel_bias_valid = bias_var.longerThan(0.f) && !bias_var.longerThan(0.1f);

            _last_accel_bias_published = accel_bias;
        }

        {
            const Vector3f bias_var{_ekf.getMagBiasVariance()};

            mag_bias.copyTo(bias.mag_bias);
            bias.mag_bias_limit = _ekf.getMagBiasLimit();
            bias_var.copyTo(bias.mag_bias_variance);
            bias.mag_bias_valid = bias_var.longerThan(0.f) && !bias_var.longerThan(0.1f);

            _last_mag_bias_published = mag_bias;
        }

        bias.timestamp = timestamp;
        _sink.publish(bias);

        _last_sensor_bias_published = bias.timestamp;
    }
}

void ReplayPublisher::PublishWindEstimate(uint64_t timestamp)
{
    if (_ekf.get_wind_status()) {
        // Publish wind estimate only if ekf declares them valid
        wind_s wind{};
        wind.timestamp_sample = _ekf.time_delayed_us();

        const Vector2f wind_vel = _ekf.getWindVelocity();
        const Vector2f wind_vel_var = _ekf.getWindVelocityVariance();

        wind.tas_innov = _ekf.aid_src_airspeed().innovation;
        wind.tas_innov_var = _ekf.aid_src_airspeed().innovation_variance;
        wind.beta_innov = _ekf.aid_src_sideslip().innovation;
        // Keep the v1.17.0 assignment order for replay parity.
        wind.beta_innov = _ekf.aid_src_sideslip().innovation_variance;

        wind.windspeed_north = wind_vel(0);
        wind.windspeed_east = wind_vel(1);
        wind.variance_north = wind_vel_var(0);
        wind.variance_east = wind_vel_var(1);
        wind.timestamp = timestamp;

        _sink.publish(wind);
    }
}

void ReplayPublisher::PublishEventFlags(uint64_t timestamp)
{
    // information events
    uint32_t information_events = _ekf.information_event_status().value;
    bool information_event_updated = false;

    if (information_events != 0) {
        information_event_updated = true;
        _filter_information_event_changes++;
    }

    if (information_event_updated) {
        estimator_event_flags_s event_flags{};
        event_flags.timestamp_sample = _ekf.time_delayed_us();

        event_flags.information_event_changes = _filter_information_event_changes;
        event_flags.gps_checks_passed = _ekf.information_event_flags().gps_checks_passed;
        event_flags.reset_vel_to_gps = _ekf.information_event_flags().reset_vel_to_gps;
        event_flags.reset_vel_to_flow = _ekf.information_event_flags().reset_vel_to_flow;
        event_flags.reset_vel_to_vision = _ekf.information_event_flags().reset_vel_to_vision;
        event_flags.reset_vel_to_zero = _ekf.information_event_flags().reset_vel_to_zero;
        event_flags.reset_pos_to_last_known = _ekf.information_event_flags().reset_pos_to_last_known;
        event_flags.reset_pos_to_gps = _ekf.information_event_flags().reset_pos_to_gps;
        event_flags.reset_pos_to_vision = _ekf.information_event_flags().reset_pos_to_vision;
        event_flags.starting_gps_fusion = _ekf.information_event_flags().starting_gps_fusion;
        event_flags.starting_vision_pos_fusion = _ekf.information_event_flags().starting_vision_pos_fusion;
        event_flags.starting_vision_vel_fusion = _ekf.information_event_flags().starting_vision_vel_fusion;
        event_flags.starting_vision_yaw_fusion = _ekf.information_event_flags().starting_vision_yaw_fusion;
        event_flags.yaw_aligned_to_imu_gps = _ekf.information_event_flags().yaw_aligned_to_imu_gps;
        event_flags.reset_hgt_to_baro = _ekf.information_event_flags().reset_hgt_to_baro;
        event_flags.reset_hgt_to_gps = _ekf.information_event_flags().reset_hgt_to_gps;
        event_flags.reset_hgt_to_rng = _ekf.information_event_flags().reset_hgt_to_rng;
        event_flags.reset_hgt_to_ev = _ekf.information_event_flags().reset_hgt_to_ev;

        event_flags.timestamp = timestamp;
        _last_event = event_flags;
        _sink.publish(_last_event);

        _ekf.clear_information_events();

    } else if ((_last_event.timestamp != 0) && (timestamp >= _last_event.timestamp + 1'000'000)) {
        // continue publishing periodically
        _last_event.timestamp = timestamp;
        _sink.publish(_last_event);
    }
}

void ReplayPublisher::PublishStatus(uint64_t timestamp)
{
    estimator_status_s status{};
    status.timestamp_sample = _ekf.time_delayed_us();

    _ekf.getOutputTrackingError().copyTo(status.output_tracking_error);

    // only report enabled GPS check failures (the param indexes are shifted by 1 bit, because they don't
    // include the GPS Fix bit, which is always checked)
    status.gps_check_fail_flags =
        _ekf.gps_check_fail_status().value & (((uint16_t)_ekf.getParamHandle()->ekf2_gps_check << 1) | 1);

    status.control_mode_flags = _ekf.control_status().value;
    status.filter_fault_flags = _ekf.fault_status().value;

    // vel_test_ratio
    float vel_xy_test_ratio = _ekf.getHorizontalVelocityInnovationTestRatio();
    float vel_z_test_ratio = _ekf.getVerticalVelocityInnovationTestRatio();

    if (PX4_ISFINITE(vel_xy_test_ratio) && PX4_ISFINITE(vel_z_test_ratio)) {
        status.vel_test_ratio = math::max(vel_xy_test_ratio, vel_z_test_ratio);

    } else if (PX4_ISFINITE(vel_xy_test_ratio)) {
        status.vel_test_ratio = vel_xy_test_ratio;

    } else if (PX4_ISFINITE(vel_z_test_ratio)) {
        status.vel_test_ratio = vel_z_test_ratio;

    } else {
        status.vel_test_ratio = NAN;
    }

    status.hdg_test_ratio = _ekf.getHeadingInnovationTestRatio();
    status.pos_test_ratio = _ekf.getHorizontalPositionInnovationTestRatio();
    status.hgt_test_ratio = _ekf.getVerticalPositionInnovationTestRatio();
    status.tas_test_ratio = _ekf.getAirspeedInnovationTestRatio();
    status.hagl_test_ratio = _ekf.getHeightAboveGroundInnovationTestRatio();
    status.beta_test_ratio = _ekf.getSyntheticSideslipInnovationTestRatio();

    _ekf.get_ekf_lpos_accuracy(&status.pos_horiz_accuracy, &status.pos_vert_accuracy);
    status.solution_status_flags = _ekf.get_ekf_soln_status();

    // reset counters
    status.reset_count_vel_ne = _ekf.state_reset_status().reset_count.velNE;
    status.reset_count_vel_d = _ekf.state_reset_status().reset_count.velD;
    status.reset_count_pos_ne = _ekf.state_reset_status().reset_count.posNE;
    status.reset_count_pod_d = _ekf.state_reset_status().reset_count.posD;
    status.reset_count_quat = _ekf.state_reset_status().reset_count.quat;

    static constexpr float kMinTestRatioPreflight = 0.5f;
    status.pre_flt_fail_innov_heading = (kMinTestRatioPreflight < status.hdg_test_ratio);
    status.pre_flt_fail_innov_height = (kMinTestRatioPreflight < status.hgt_test_ratio);
    status.pre_flt_fail_innov_pos_horiz = (kMinTestRatioPreflight < status.pos_test_ratio);
    status.pre_flt_fail_innov_vel_horiz = (kMinTestRatioPreflight < vel_xy_test_ratio);
    status.pre_flt_fail_innov_vel_vert = (kMinTestRatioPreflight < vel_z_test_ratio);

    status.pre_flt_fail_mag_field_disturbed = _ekf.control_status_flags().mag_field_disturbed;

    _ekf.get_mag_checks(status.mag_inclination_deg, status.mag_inclination_ref_deg, status.mag_strength_gs,
                        status.mag_strength_ref_gs);

    status.timestamp = timestamp;
    _sink.publish(status);
}

void ReplayPublisher::PublishAidSourceStatus(uint64_t timestamp)
{
    // Independent cursors per topic. Do not do string lookups on an unchanged sample.
    const auto send = [&](const char *topic, const auto &sample, uint64_t &last) {
        if (sample.timestamp_sample > last) {
            auto message = sample;
            message.estimator_instance = 0;
            message.timestamp = timestamp;
            _sink.publish(topic, message);
            last = sample.timestamp_sample;
        }
    };
    send("estimator_aid_src_airspeed", _ekf.aid_src_airspeed(), _last_aid.airspeed);
    send("estimator_aid_src_sideslip", _ekf.aid_src_sideslip(), _last_aid.sideslip);
    send("estimator_aid_src_baro_hgt", _ekf.aid_src_baro_hgt(), _last_aid.baro_hgt);
    send("estimator_aid_src_drag", _ekf.aid_src_drag(), _last_aid.drag);
    send("estimator_aid_src_rng_hgt", _ekf.aid_src_rng_hgt(), _last_aid.rng_hgt);
    send("estimator_aid_src_fake_pos", _ekf.aid_src_fake_pos(), _last_aid.fake_pos);
    send("estimator_aid_src_fake_hgt", _ekf.aid_src_fake_hgt(), _last_aid.fake_hgt);
    send("estimator_aid_src_ev_hgt", _ekf.aid_src_ev_hgt(), _last_aid.ev_hgt);
    send("estimator_aid_src_ev_pos", _ekf.aid_src_ev_pos(), _last_aid.ev_pos);
    send("estimator_aid_src_ev_vel", _ekf.aid_src_ev_vel(), _last_aid.ev_vel);
    send("estimator_aid_src_ev_yaw", _ekf.aid_src_ev_yaw(), _last_aid.ev_yaw);
    send("estimator_aid_src_gnss_hgt", _ekf.aid_src_gnss_hgt(), _last_aid.gnss_hgt);
    send("estimator_aid_src_gnss_pos", _ekf.aid_src_gnss_pos(), _last_aid.gnss_pos);
    send("estimator_aid_src_gnss_vel", _ekf.aid_src_gnss_vel(), _last_aid.gnss_vel);
    send("estimator_aid_src_gnss_yaw", _ekf.aid_src_gnss_yaw(), _last_aid.gnss_yaw);
    send("estimator_aid_src_mag", _ekf.aid_src_mag(), _last_aid.mag);
    send("estimator_aid_src_gravity", _ekf.aid_src_gravity(), _last_aid.gravity);
    send("estimator_aid_src_aux_vel", _ekf.aid_src_aux_vel(), _last_aid.aux_vel);
    send("estimator_aid_src_optical_flow", _ekf.aid_src_optical_flow(), _last_aid.optical_flow);
}

void ReplayPublisher::PublishInnovations(uint64_t timestamp)
{
    const auto send = [&](const char *topic, auto get, float heading, float hagl_rate) {
        estimator_innovations_s msg{};
        msg.timestamp = timestamp;
        msg.timestamp_sample = _ekf.time_delayed_us();
        for (int i = 0; i < 2; ++i) {
            msg.gps_hvel[i] = get(_ekf.aid_src_gnss_vel())[i];
        }
        msg.gps_vvel = get(_ekf.aid_src_gnss_vel())[2];
        for (int i = 0; i < 2; ++i) {
            msg.gps_hpos[i] = get(_ekf.aid_src_gnss_pos())[i];
        }
        msg.gps_vpos = get(_ekf.aid_src_gnss_hgt());
        for (int i = 0; i < 2; ++i) {
            msg.ev_hvel[i] = get(_ekf.aid_src_ev_vel())[i];
        }
        msg.ev_vvel = get(_ekf.aid_src_ev_vel())[2];
        for (int i = 0; i < 2; ++i) {
            msg.ev_hpos[i] = get(_ekf.aid_src_ev_pos())[i];
        }
        msg.ev_vpos = get(_ekf.aid_src_ev_hgt());
        msg.rng_vpos = get(_ekf.aid_src_rng_hgt());
        msg.baro_vpos = get(_ekf.aid_src_baro_hgt());
        for (int i = 0; i < 2; ++i) {
            msg.aux_hvel[i] = get(_ekf.aid_src_aux_vel())[i];
        }
        for (int i = 0; i < 2; ++i) {
            msg.flow[i] = get(_ekf.aid_src_optical_flow())[i];
        }
        msg.heading = heading;
        for (int i = 0; i < 3; ++i) {
            msg.mag_field[i] = get(_ekf.aid_src_mag())[i];
        }
        for (int i = 0; i < 3; ++i) {
            msg.gravity[i] = get(_ekf.aid_src_gravity())[i];
        }
        for (int i = 0; i < 2; ++i) {
            msg.drag[i] = get(_ekf.aid_src_drag())[i];
        }
        msg.airspeed = get(_ekf.aid_src_airspeed());
        msg.beta = get(_ekf.aid_src_sideslip());
        msg.hagl = get(_ekf.aid_src_rng_hgt());
        msg.hagl_rate = hagl_rate;
        _sink.publish(topic, msg);
    };
    send(
        "estimator_innovations", [](const auto &s) -> const auto & { return s.innovation; }, _ekf.getHeadingInnov(),
        _ekf.getHaglRateInnov());
    send(
        "estimator_innovation_test_ratios", [](const auto &s) -> const auto & { return s.test_ratio; },
        _ekf.getHeadingInnovRatio(), _ekf.getHaglRateInnovRatio());
    send(
        "estimator_innovation_variances", [](const auto &s) -> const auto & { return s.innovation_variance; },
        _ekf.getHeadingInnovVar(), _ekf.getHaglRateInnovVar());
}

void ReplayPublisher::PublishStates(uint64_t timestamp)
{
    // publish estimator states
    estimator_states_s states{};
    states.timestamp_sample = _ekf.time_delayed_us();
    const auto state_vector = _ekf.state().vector();
    state_vector.copyTo(states.states);
    states.n_states = state_vector.size();
    _ekf.covariances_diagonal().copyTo(states.covariances);
    states.timestamp = timestamp;
    _sink.publish(states);
}

void ReplayPublisher::PublishBaroBias(uint64_t timestamp)
{
    if (_ekf.aid_src_baro_hgt().timestamp_sample != 0) {
        const BiasEstimator::status &status = _ekf.getBaroBiasEstimatorStatus();

        if (fabsf(status.bias - _last_baro_bias_published) > 1e-6f) {
            _sink.publish("estimator_baro_bias",
                          bias_message(status, _ekf.aid_src_baro_hgt().timestamp_sample, timestamp));

            _last_baro_bias_published = status.bias;
        }
    }
}

void ReplayPublisher::PublishEvPosBias(uint64_t timestamp)
{
    if (_ekf.aid_src_ev_hgt().timestamp_sample) {

        estimator_bias3d_s bias{};

        // height
        BiasEstimator::status bias_est_status[3];
        bias_est_status[0] = _ekf.getEvPosBiasEstimatorStatus(0);
        bias_est_status[1] = _ekf.getEvPosBiasEstimatorStatus(1);
        bias_est_status[2] = _ekf.getEvHgtBiasEstimatorStatus();

        for (int i = 0; i < 3; i++) {
            bias.bias[i] = bias_est_status[i].bias;
            bias.bias_var[i] = bias_est_status[i].bias_var;

            bias.innov[i] = bias_est_status[i].innov;
            bias.innov_var[i] = bias_est_status[i].innov_var;
            bias.innov_test_ratio[i] = bias_est_status[i].innov_test_ratio;
        }

        const Vector3f bias_vec{bias.bias};

        if ((bias_vec - _last_ev_bias_published).longerThan(0.01f)) {
            bias.timestamp_sample = _ekf.aid_src_ev_hgt().timestamp_sample;
            bias.timestamp = timestamp;
            _sink.publish(bias);

            _last_ev_bias_published = Vector3f(bias.bias);
        }
    }
}

void ReplayPublisher::PublishGnssHgtBias(uint64_t timestamp)
{
    if (_ekf.get_gps_sample_delayed().time_us != 0) {
        const BiasEstimator::status &status = _ekf.getGpsHgtBiasEstimatorStatus();

        if (fabsf(status.bias - _last_gnss_hgt_bias_published) > 1e-6f) {
            _sink.publish("estimator_gnss_hgt_bias",
                          bias_message(status, _ekf.get_gps_sample_delayed().time_us, timestamp));

            _last_gnss_hgt_bias_published = status.bias;
        }
    }
}

void ReplayPublisher::PublishGpsStatus(uint64_t timestamp)
{
    const uint64_t timestamp_sample = _ekf.get_gps_sample_delayed().time_us;

    if (timestamp_sample == _last_gps_status_published) {
        return;
    }

    estimator_gps_status_s estimator_gps_status{};
    estimator_gps_status.timestamp_sample = timestamp_sample;

    estimator_gps_status.position_drift_rate_horizontal_m_s = _ekf.gps_horizontal_position_drift_rate_m_s();
    estimator_gps_status.position_drift_rate_vertical_m_s = _ekf.gps_vertical_position_drift_rate_m_s();
    estimator_gps_status.filtered_horizontal_speed_m_s = _ekf.gps_filtered_horizontal_velocity_m_s();

    estimator_gps_status.checks_passed = _ekf.gps_checks_passed();

    estimator_gps_status.check_fail_gps_fix = _ekf.gps_check_fail_status_flags().fix;
    estimator_gps_status.check_fail_min_sat_count = _ekf.gps_check_fail_status_flags().nsats;
    estimator_gps_status.check_fail_max_pdop = _ekf.gps_check_fail_status_flags().pdop;
    estimator_gps_status.check_fail_max_horz_err = _ekf.gps_check_fail_status_flags().hacc;
    estimator_gps_status.check_fail_max_vert_err = _ekf.gps_check_fail_status_flags().vacc;
    estimator_gps_status.check_fail_max_spd_err = _ekf.gps_check_fail_status_flags().sacc;
    estimator_gps_status.check_fail_max_horz_drift = _ekf.gps_check_fail_status_flags().hdrift;
    estimator_gps_status.check_fail_max_vert_drift = _ekf.gps_check_fail_status_flags().vdrift;
    estimator_gps_status.check_fail_max_horz_spd_err = _ekf.gps_check_fail_status_flags().hspeed;
    estimator_gps_status.check_fail_max_vert_spd_err = _ekf.gps_check_fail_status_flags().vspeed;
    estimator_gps_status.check_fail_spoofed_gps = _ekf.gps_check_fail_status_flags().spoofed;

    estimator_gps_status.timestamp = timestamp;
    _sink.publish(estimator_gps_status);

    _last_gps_status_published = timestamp_sample;
}

void ReplayPublisher::PublishYawEstimatorStatus(uint64_t timestamp)
{
    static_assert(sizeof(yaw_estimator_status_s::yaw) / sizeof(float) == N_MODELS_EKFGSF,
                  "yaw_estimator_status_s::yaw wrong size");

    yaw_estimator_status_s yaw_est_test_data{};

    if (_ekf.getDataEKFGSF(&yaw_est_test_data.yaw_composite, &yaw_est_test_data.yaw_variance, yaw_est_test_data.yaw,
                           yaw_est_test_data.innov_vn, yaw_est_test_data.innov_ve, yaw_est_test_data.weight)) {

        yaw_est_test_data.yaw_composite_valid = _ekf.isYawEmergencyEstimateAvailable();
        yaw_est_test_data.timestamp_sample = _ekf.time_delayed_us();
        yaw_est_test_data.timestamp = timestamp;

        _sink.publish(yaw_est_test_data);
    }
}

void ReplayPublisher::PublishOpticalFlowVel(uint64_t timestamp)
{
    const uint64_t timestamp_sample = _ekf.aid_src_optical_flow().timestamp_sample;

    if ((timestamp_sample != 0) && (timestamp_sample > _optical_flow_vel_pub_last)) {

        vehicle_optical_flow_vel_s flow_vel{};
        flow_vel.timestamp_sample = _ekf.aid_src_optical_flow().timestamp_sample;

        _ekf.getFlowVelBody().copyTo(flow_vel.vel_body);
        _ekf.getFlowVelNE().copyTo(flow_vel.vel_ne);

        _ekf.getFilteredFlowVelBody().copyTo(flow_vel.vel_body_filtered);
        _ekf.getFilteredFlowVelNE().copyTo(flow_vel.vel_ne_filtered);

        _ekf.getFlowUncompensated().copyTo(flow_vel.flow_rate_uncompensated);
        _ekf.getFlowCompensated().copyTo(flow_vel.flow_rate_compensated);

        _ekf.getFlowGyro().copyTo(flow_vel.gyro_rate);

        _ekf.getFlowGyroBias().copyTo(flow_vel.gyro_bias);
        _ekf.getFlowRefBodyRate().copyTo(flow_vel.ref_gyro);

        flow_vel.timestamp = timestamp;

        _sink.publish(flow_vel);

        _optical_flow_vel_pub_last = timestamp_sample;
    }
}

} // namespace px4_ekf2
