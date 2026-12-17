# EKF2 Replay

Run the standalone PX4 v1.17.0 estimator over an EKF2 input file. Each line of the file is a parameter or one PX4 sample, and [run_ekf2.cpp](run_ekf2.cpp) passes each sample to the filter with the matching `set...Data()` call. Make an input file from a PX4 v1.9.0–v1.17.0 ULog with [ulog2ekf2](../ulog2ekf2/README.md), or write one from your own data. [Command parser](main.cpp)

## Command line

```sh
ekf2-replay flight.ekf2
ekf2-replay flight.ekf2 --csv flight.csv
ekf2-replay flight.ekf2 --use-log-params --csv flight.csv
ekf2-replay flight.ekf2 --config my.ini --csv flight.csv
ekf2-replay flight.ekf2 --use-log-params --detailed topics.zip
ekf2-replay flight.ekf2 --use-log-params --csv flight.csv --detailed topics.zip
```

The default **simple** CSV contains 17 columns and one row per IMU frame. **Detailed** output writes one ZIP with separate [topic CSVs](OUTPUTS.md#detailed-output). Specify both options to get both outputs from a single run. Without either option the command prints the summary only. Estimator messages go to stderr.

Run `python replay/test_detailed.py PATH_TO_EKF2_REPLAY` from the repository root to check both formats with the sample log.

## Input file

Comma-separated lines, in the order they are passed to the estimator. The first field names the line type. Lines starting with `#` are ignored. Times are microseconds on one monotonic clock. Units and frames follow the [PX4 EKF2 conventions](../README.md#coordinate-frames-and-units) and the [PX4 sample types](../ekf2/px4_ekf2/src/modules/ekf2/EKF/common.h).

- `param` lines come first. The `imu` line starts an IMU frame, and the lines after it are the aiding inputs of that frame. `update()` runs before the next `imu` line and at the end of the file.
- `nan` marks a value that is not available. Flags are `0` or `1`.

| Type | Fields after the type | EKF2 call |
|---|---|---|
| `param` | name, value | `ParameterSet::set()`, with `--use-log-params` |
| `imu` | time_us, delta angle dt (s), delta angle x y z (rad), delta velocity dt (s), delta velocity x y z (m/s), clipping mask (bits 0-2), gyro bias reset, accel bias reset | `setIMUData()` |
| `baro` | time_us, height (m), reset, air density (kg/m³) | `setBaroData()`, `set_air_density()` |
| `mag` | time_us, field x y z (gauss), reset | `setMagData()` |
| `gps` | time_us, latitude (deg), longitude (deg), altitude (m), velocity N E D (m/s), hacc (m), vacc (m), sacc (m/s), fix type, satellites, pdop, yaw (rad), yaw accuracy (rad), yaw offset (rad), spoofed | `setGpsData()` |
| `vision` | time_us, position x y z (m), velocity x y z (m/s), quaternion w x y z, position variance x y z, velocity variance x y z, orientation variance x y z, position frame (0 NED, 1 FRD), velocity frame (0 NED, 1 FRD, 2 body FRD), reset counter, quality (-1 to 100) | `setExtVisionData()` |
| `range` | time_us, distance (m), quality (-1 to 100), minimum distance (m), maximum distance (m) | `setRangeData()`, `set_rangefinder_limits()` |
| `airspeed` | time_us, true airspeed (m/s), EAS to TAS ratio, synthetic | `setSyntheticAirspeed()`, `setAirspeedData()` |
| `flow` | time_us, flow rate x y (rad/s), gyro rate x y z (rad/s), quality (0 to 255), maximum flow rate (rad/s), minimum ground distance (m), maximum ground distance (m) | `set_optical_flow_limits()`, `setOpticalFlowData()` |
| `flags` | time_us, in air, at rest, ground effect, fixed wing, tailsitter | `setSystemFlagData()`. A tailsitter turns off sideslip fusion, as in PX4's EKF2 module. |

```text
param,EKF2_HGT_REF,0.0
imu,1010000,0.01,0.0,0.0,0.0,0.01,0.0,0.0,-0.0980665,0,1,1
baro,1007965,110.0,0,1.21
gps,1009940,47.0,8.0,110.0,0.0,0.0,0.0,0.5,0.8,0.2,3,14,1.3601471,nan,nan,nan,0
mag,1008465,0.22,-0.0,0.41,0
flags,1010000,0,1,0,0,0
imu,1020000,0.01,0.0,0.0,0.0,0.01,0.0,0.0,-0.0980665,0,0,0
```

## Parameters

The initial settings are the firmware defaults. With `--use-log-params`, the `param` lines of the input file are applied next. Values outside a parameter's range or enumeration are ignored. An optional user INI is applied last and can contain just one assignment. Parameter names and descriptions follow the PX4 v1.17.0 parameter metadata. [INI template to copy](../ekf2/ekf2-v1.17.0-template.ini) · [PX4 parameter reference](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference)

```ini
[EKF2]
EKF2_BARO_NOISE = 2.0
```

[Outputs and diagnostics](OUTPUTS.md)
