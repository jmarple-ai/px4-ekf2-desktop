# EKF2 Replay outputs and diagnostics

## Replay results

| Quantity | Where to find it | How to use it |
|---|---|---|
| Fusion delay and update interval | `flight.csv` (`ekf2-replay flight.ekf2 --csv flight.csv`) | Select rows with `ekf_updated == 1`. Differences between consecutive `timestamp_us` values give the update interval in µs. Where `0 < delayed_us <= timestamp_us`, the fusion delay is `(timestamp_us - delayed_us) / 1000` in ms. The delayed timestamp can repeat at startup. |
| Horizontal trajectory and speed | `flight.csv` | Plot `east_m` horizontally and `north_m` vertically with equal metre scales. Compute horizontal speed in m/s as `hypot(vn_m_s, ve_m_s)`. |
| Alignment and position validity | `flight.csv` | Read `tilt_aligned`, `yaw_aligned`, `xy_valid` and `z_valid` at the IMU timestamp. |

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
