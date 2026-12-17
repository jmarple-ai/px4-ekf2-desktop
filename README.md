# PX4 EKF2 Desktop

PX4 EKF2 normally runs within the PX4 environment, relying on its parameter system, uORB messaging, and module scheduling. Testing code changes typically requires a PX4 SITL build.

This project builds PX4 v1.17.0 EKF2 as a standalone C++17 library for Windows and Linux, so you can modify it and run it with sensor data extracted from PX4 logs (ULog).

## Quick start (Windows x86-64)

1. Download the Windows ZIP from [Releases](../../releases) and extract it.
2. In the extracted folder, run:

   ```bat
   bin\ekf2-replay.exe logs\sample.ekf2 --csv sample.csv
   ```

   This writes `sample.csv` in the extracted folder.

3. Open `sample.csv`. Each row is one IMU frame: local NED position and velocity, roll, pitch and yaw, and the estimator's alignment and validity flags.

The command prints `3800 IMU frames | 1900 aiding inputs`. `logs/sample.ekf2` was converted from `logs/sample.ulg`. On Linux, [build from source](#build-from-source) and run `build/replay/ekf2-replay` with the same arguments.

## What is in this repository

| Directory | Contents |
|---|---|
| [ekf2](ekf2/README.md) | PX4 v1.17.0 EKF2 sources, the parameter INI and a small C++ API (`ekf2_standalone::core`) |
| [replay](replay/README.md) | `ekf2-replay`: runs the estimator over an EKF2 input file and writes the estimate |
| [ulog2ekf2](ulog2ekf2/README.md) | `ulog2ekf2.py`: converts ULogs from supported PX4 releases into EKF2 input files (Python, pyulog) |
| [logs](logs) | Synthetic sample log and its EKF2 input file |

## Replay your own log

The converter automatically detects the PX4 firmware version from ULog metadata and supports [32 releases from v1.9.0 through v1.17.0](ulog2ekf2/px4_releases.json). Replay uses PX4 v1.17.0 EKF2 for all supported inputs. The converter needs Python 3.9 or later and [pyulog](https://github.com/PX4/pyulog).

```bat
pip install -r ulog2ekf2\requirements.txt
python ulog2ekf2\ulog2ekf2.py flight.ulg
bin\ekf2-replay.exe flight.ekf2 --csv flight.csv
bin\ekf2-replay.exe flight.ekf2 --use-log-params --config my.ini --csv flight.csv
bin\ekf2-replay.exe flight.ekf2 --use-log-params --detailed topics.zip
```

- **Simple output (default CSV format)** uses `--csv flight.csv` for one 17-column row per IMU frame. Without a file option the command still prints only the summary.
- **Detailed output** uses `--detailed topics.zip` for separate position, attitude, status and diagnostic CSVs. Both options can run together. [Topic list and timing](replay/OUTPUTS.md#detailed-output)
- `ulog2ekf2.py` writes `flight.ekf2` next to the log. If the log was recorded with the EKF2 replay profile (`SDLOG_PROFILE`) and one estimator, it uses the inputs the estimator received in flight. Otherwise it selects one IMU and one instance of each aiding sensor: `--list-sensors` shows the candidates and `--sensor "imu=vehicle_imu[1]"` changes a choice. [Converter options](ulog2ekf2/README.md)
- `--use-log-params` applies the EKF2 parameters recorded in the log. `--config` applies a partial INI last. [INI template to copy](ekf2/ekf2-v1.17.0-template.ini)

## Use the library

```cpp
#include <ekf2_standalone.hpp>

auto filter = ekf2_standalone::make_filter();      // PX4 defaults
filter->setIMUData(ekf2_standalone::imu_from_rates(t_us, gyro_rad_s, dt, specific_force_m_s2, dt));
filter->setBaroData({t_us, baro_height_m, false});
const bool updated = filter->update();
auto estimate = ekf2_standalone::read_estimate(*filter, t_us, updated);
```

[Library reference](ekf2/README.md)

## Read and debug the estimator

To follow how EKF2 works, read in this order:

1. [replay/run_ekf2.cpp](replay/run_ekf2.cpp): the whole use of the estimator. `replay()` creates the filter and, for each IMU frame, passes the IMU sample with `feed_imu()` and the aiding samples with `feed()` through the `set...Data()` calls, then calls `update()`.
2. [ekf2/px4_ekf2/src/modules/ekf2/EKF](ekf2/px4_ekf2/src/modules/ekf2/EKF): the PX4 estimator. `ekf.cpp` contains `update()`, and `control.cpp` decides which measurements are fused.

The log handling is in the Python converter `ulog2ekf2` and is not needed to understand the estimator.

To debug, open this folder in Visual Studio or in VS Code with CMake Tools, select the `ekf2_replay` target and run it with the full path of `logs/sample.ekf2` as the argument. Breakpoints can be set directly in the PX4 sources, except in `estimator_interface.cpp`, which is compiled from a copy in `<build>/ekf2/patched` (see [Relationship to PX4](#relationship-to-px4)).

## Build from source

Requires CMake 3.18 or later and a C++17 compiler (tested on Windows with Visual Studio 18.10, MSVC 14.51 and CMake 4.3, and on Ubuntu 24.04 with GCC 13.3 and CMake 3.28.3).

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release --parallel
```

This builds the library and `ekf2-replay`. Visual Studio places executables in a `Release` subfolder of each target directory. For the library alone, configure `ekf2` as the source directory.

## Relationship to PX4

- The PX4 files in `ekf2/px4_ekf2` are unmodified copies from PX4 commit `d6f12ad1c4f70ad3230afd7d86e971421e02fef4` (v1.17.0). CMake checks them against [SHA256SUMS](ekf2/SHA256SUMS) at every configure.
- The build compiles `estimator_interface.cpp` from a changed copy, in which the `EstimatorInterface` destructor also frees the system flag buffer, which would otherwise leak. [Build rules](ekf2/CMakeLists.txt)
- PX4's parameter system, uORB message bus and module scheduling are not used. Parameters start from the compiled PX4 defaults, and measurements are passed directly to the `Ekf` object. The optional [publication adapter](ekf2/README.md#optional-uorb-publications) delivers typed messages through synchronous callbacks.

## Coordinate frames and units

The C++ API, the EKF2 input file and the replay tool use the PX4 EKF2 conventions. All axes are right-handed.

| Quantity | PX4 convention |
| --- | --- |
| Body measurements and sensor offsets | Forward, Right, Down (FRD). Gyroscope input is rad/s. Accelerometer input is specific force in m/s², including approximately -9.81 on body Z when level and stationary. |
| Integrated IMU | Body delta angle in radians and delta velocity in m/s. Pass the actual gyro and accelerometer integration periods separately in seconds. Measurement timestamps are microseconds on the same monotonic clock. |
| Local position and velocity | North, East, Down (NED), in metres and m/s. Positive local Z and vertical velocity point down. |
| Attitude | Hamilton quaternion (w, x, y, z) rotating body FRD into local NED. Positive yaw turns North toward East. The C++ Euler accessor returns roll, pitch and yaw in radians. The CSV written with `--csv` reports angles in degrees. |
| GNSS and barometer | GNSS latitude and longitude in degrees, altitude above mean sea level in metres (positive up), and velocity in NED. Barometric height is pressure altitude in metres (positive up). |
| External vision | Supply the PX4 position frame (local NED or local FRD) and velocity frame (local NED, local FRD or body FRD) with the observation. |

Body-frame magnetometer samples are in gauss. Convert ENU or FLU measurements before passing them in. [PX4 input definitions](ekf2/px4_ekf2/src/modules/ekf2/EKF/common.h)

## License

BSD 3-Clause. Third-party code keeps its own license. [LICENSE](LICENSE) · [Third-party notices](THIRD_PARTY_NOTICES.md)

This project is not affiliated with or endorsed by the PX4 project or the Dronecode Foundation.
