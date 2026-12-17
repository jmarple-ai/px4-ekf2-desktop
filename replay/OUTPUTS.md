# EKF2 Replay outputs and diagnostics

## Simple output

| Quantity | Where to find it | How to use it |
|---|---|---|
| Fusion delay and update interval | `flight.csv` (`ekf2-replay flight.ekf2 --csv flight.csv`) | Select rows with `ekf_updated == 1`. Differences between consecutive `timestamp_us` values give the update interval in µs. Where `0 < delayed_us <= timestamp_us`, the fusion delay is `(timestamp_us - delayed_us) / 1000` in ms. The delayed timestamp can repeat at startup. |
| Horizontal trajectory and speed | `flight.csv` | Plot `east_m` horizontally and `north_m` vertically with equal metre scales. Compute horizontal speed in m/s as `hypot(vn_m_s, ve_m_s)`. |
| Alignment and position validity | `flight.csv` | Read `tilt_aligned`, `yaw_aligned`, `xy_valid` and `z_valid` at the IMU timestamp. |

## Detailed output

`--detailed topics.zip` saves the following files from the running v1.17.0 filter. Each root CSV uses the topic name and indexed array fields such as `q[0]`. A topic appears only when the replay produces a record.

| File | Timing and contents |
|---|---|
| `vehicle_attitude.csv` | Predictor quaternion and resets immediately after each IMU input, before the update. PX4 replay signals unavailable attitude with a zero timestamp. |
| `vehicle_local_position.csv` | NED position and velocity, local reference, accuracy, validity and resets after a successful update. The vertical validity flag uses PX4's position-or-velocity rule. |
| `vehicle_odometry.csv`, `vehicle_global_position.csv` | Odometry on successful updates. Global position requires a valid origin and yaw alignment. |
| `yaw_estimator_status.csv`, `wind.csv` | Yaw estimator data when available and wind when valid. |
| `estimator_ev_pos_bias.csv`, `estimator_gnss_hgt_bias.csv` | External vision and GNSS bias changes. |
| `estimator_status_flags.csv`, `estimator_event_flags.csv` | Changes and periodic status or event reports. |
| `estimator_states.csv`, `estimator_status.csv` | Delayed state vector, covariance diagonal and filter diagnostics. |
| `estimator_innovations.csv`, `estimator_innovation_variances.csv`, `estimator_innovation_test_ratios.csv` | Innovation metrics per successful update. |
| `estimator_aid_src_*.csv` | One record per new aiding sample, including fusion and rejection flags. |
| `estimator_sensor_bias.csv`, `estimator_baro_bias.csv`, `estimator_gps_status.csv`, `estimator_optical_flow_vel.csv` | Sensor bias estimates, GNSS checks and optical flow diagnostics when available. |

Timestamps are in microseconds. The simple CSV records the post-update estimate on every IMU frame, including frames where `ekf_updated` is zero. Use timestamps to join tables. Status and diagnostics may refer to the delayed fusion horizon.

The desktop replay creates a single filter. The optional [publisher](../ekf2/README.md#optional-uorb-publications) sends typed messages during the same pass. Verbose estimator diagnostics are enabled for detailed output regardless of firmware logging rates. The CSV sink writes message fields by name. It does not call the filter.

The ZIP contains only desktop estimator outputs. Sensor input topics, the firmware scheduler's `ekf2_timestamps`, calibration history, ellipsoid separation and hardware identifiers omitted by the `.ekf2` conversion cannot be recovered from that file. Aiding device IDs may be zero. The desktop filter reports the bias estimates it holds without the firmware's sensor-selection metadata. Topic availability and rates can differ from the source ULog.

The writer stages topic files next to the destination, then publishes the ZIP on success. It uses DEFLATE when CMake finds zlib and stored entries otherwise. The ZIP32 archive and each member must be smaller than 4 GiB.

## Recorded diagnostics and C++ accessors

To inspect the quantities below during a replay in a C++ application, read the filter after an EKF update. [EKF diagnostic accessors](../ekf2/px4_ekf2/src/modules/ekf2/EKF/ekf.h)

| Quantity | Recorded uORB topic, when present | C++ accessor on the replay filter |
|---|---|---|
| GNSS position and velocity innovations | `estimator_aid_src_gnss_pos`, `estimator_aid_src_gnss_vel` | `aid_src_gnss_pos()`, `aid_src_gnss_vel()` |
| Barometric height innovation | `estimator_aid_src_baro_hgt` | `aid_src_baro_hgt()` |
| Gyroscope and accelerometer biases | `estimator_sensor_bias` | `getGyroBias()` in rad/s, `getAccelBias()` in m/s². Use `getGyroBiasVariance()` and `getAccelBiasVariance()` for the per-axis variances. |

For aid-source diagnostics, use `timestamp_sample` to count distinct observations. A `test_ratio` above 1 exceeds the innovation gate. The `fused` flag and `time_last_fuse` identify successful fusion. [PX4 aid-source fields](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/msg/EstimatorAidSource3d.msg)

The C++ filter also exposes `getOutputTrackingError()` for the angular (rad), velocity (m/s) and position (m) tracking errors, and `getPositionVariance()` and `getVelocityVariance()` for per-axis state variances. [Output predictor](../ekf2/px4_ekf2/src/modules/ekf2/EKF/output_predictor/output_predictor.h)

## Comparing with the flight log

When comparing recorded and replay estimates, align the sample clocks and local origins, use the same coordinate frames and account for estimator resets. Wrap heading differences to ±180°. [Coordinate frames and units](../README.md#coordinate-frames-and-units) · [PX4 EKF2 tuning guide](https://docs.px4.io/v1.17/en/advanced_config/tuning_the_ecl_ekf)
