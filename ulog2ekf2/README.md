# ulog2ekf2

Convert a PX4 v1.9.0–v1.17.0 ULog into the [EKF2 input file](../replay/README.md#input-file) that `ekf2-replay` reads. The Python script reads the log with [pyulog](https://github.com/PX4/pyulog) and does the work of PX4's EKF2 module: it reads the logged topics, turns them into PX4 sample types and decides which samples are passed with each IMU frame. [Command parser](ulog2ekf2.py) · [Topic conversion](samples.py)

This converter was written with [Claude Code](https://claude.com/claude-code).

## Command line

Python 3.9 or later is required.

```sh
pip install -r requirements.txt
python ulog2ekf2.py flight.ulg
python ulog2ekf2.py flight.ulg --output other.ekf2
python ulog2ekf2.py flight.ulg --list-sensors
python ulog2ekf2.py flight.ulg --sensor "imu=vehicle_imu[2]"
python ulog2ekf2.py flight.ulg --sensor "imu=sensor_combined[0]" --sensor "gps=vehicle_gps_position[0]" --sensor mag=none
```

`--list-sensors` and `--sensor` apply to logs without a recorded EKF2 schedule. `logs/sample.ulg` has one, so they cannot be tried with it.

By default the output is written next to the log with the extension `.ekf2`. The converter prints a summary and writes notes on skipped samples and logging dropouts to stderr. The EKF2 parameters recorded at log start become `param` lines, which `ekf2-replay --use-log-params` applies.

## Choose the input

- **EKF2 replay recordings with one schedule** use `ekf2_timestamps[0]` and `sensor_combined[0]` directly. The input file then holds the samples PX4's estimator received with each IMU frame during the flight. [Recorded schedule](recorded_schedule.py)
- **EKF2 replay recordings with additional schedules** use sensor selection. The default IMU is the first compatible `vehicle_imu` instance, which supplies delta angle, delta velocity and integration intervals on its own sample clock. `sensor_combined` can also be selected when recorded. [PX4 sensor device types](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/drivers/drv_sensor.h)
- **Other PX4 ULogs** use sensor selection: one IMU and one instance per aiding sensor. Use `--sensor GROUP=none` to omit an aiding source. [Selection and scheduling](selected_sensors.py)

Recording rate (Hz) in the `--list-sensors` output comes from the median publication interval. IMU sources use their recorded integration intervals. Aiding sensors are the topics PX4 passes to EKF2, such as `vehicle_gps_position`, so raw driver topics such as `sensor_accel` cannot be selected. Sensor selection passes the latest valid aiding observation at each IMU frame. The conversion uses the logged values of `EKF2_GPS_YAW_OFF`, `EKF2_EV_NOISE_MD`, `EKF2_EVP_NOISE`, `EKF2_EVV_NOISE`, `EKF2_EVA_NOISE`, `ASPD_SCALE_1` (v1.13 and later) or `ASPD_SCALE` (v1.12), and `EKF2_ARSP_THR` (v1.12 and earlier), as PX4's EKF2 module did during the flight.

The converter identifies the release from the log's release version and Git commit. For a build based on a supported release that does not identify itself as one, add `--release` with the release tag, for example `--release v1.17.0`. [Release commits](px4_releases.json) · [Topic layouts](px4_replay_fields.json)
