# EKF2 C++ library

The public entry point creates a PX4 v1.17.0 `Ekf` instance. Use the PX4 sample types and supply measurements in timestamp order. Send the IMU sample, set the aiding measurements available at that time, and call `update()`. The output predictor supplies attitude, velocity and position at the current IMU time. The covariance belongs to the delayed fusion horizon. [Public header](include/ekf2_standalone.hpp) · [Use with recorded data](../replay/run_ekf2.cpp)

```cpp
#include <ekf2_standalone.hpp>

int main()
{
    auto filter = ekf2_standalone::make_filter("my.ini");
    // Feed imuSample and aiding measurements, then call filter->update().
}
```

## Configure a filter

`make_filter()` uses the compiled firmware defaults. `make_filter("my.ini")` applies the user file, relative to the working directory, over them. The file can provide a subset of the parameters. Copy [ekf2-v1.17.0-template.ini](ekf2-v1.17.0-template.ini), which lists every parameter with its PX4 default, to start a user file. Create a new filter to apply an edited file.

File and validation errors are reported as `std::runtime_error`. [Parameter reader](ekf2_standalone.cpp)

```ini
[EKF2]
# Barometric height observation noise, in metres
EKF2_BARO_NOISE = 2.0
```

The template's comments carry the PX4 parameter name, description, type, default, unit, bounds and bit or enumeration labels where defined. Names are case-sensitive. Use decimal integers for integers, enumerations and bitmasks. Floating-point values accept a decimal point and exponent notation. A number sign or semicolon starts a comment. The reader supports a UTF-8 BOM and Windows line endings. Duplicate keys, unknown names, invalid enumerations, out-of-range values and incompatible prediction period/sensor delay combinations produce an error.

The 126 settings include 123 EKF module parameter bindings and `EKF2_REQ_GPS_H`, `EKF2_TAU_POS` and `EKF2_TAU_VEL`. The standalone interface accepts up to 4294 s for the unsigned 32-bit GNSS health time in microseconds, and 0–1 s for the velocity tracking time constant. Estimator selection, multi-instance scheduling and PX4 logging belong to the firmware module. [PX4 EKF2 module](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/EKF2.cpp) · [PX4 parameter reference](https://docs.px4.io/v1.17/en/advanced_config/parameter_reference)

## C++ helpers

`ParameterSet` starts with the 126 compiled defaults. `overlay_ini()` applies a complete or partial file after validating the full file. `set()` returns `accepted`, `unknown` or `invalid`. Choose the parameter layers before the first IMU sample. `make_filter(parameters)` checks the final sensor delays and prediction period together.

```cpp
ekf2_standalone::ParameterSet parameters;
parameters.overlay_ini("my.ini");
if (parameters.set("EKF2_BARO_NOISE", 2.0) != ekf2_standalone::ParameterStatus::accepted) {
    throw std::runtime_error("Invalid barometer noise");
}
auto filter = ekf2_standalone::make_filter(parameters);
```

`imu_from_rates()` integrates interval-average angular velocity and specific force in body FRD. `imu_from_deltas()` takes already integrated measurements. Both accept separate integration intervals and the PX4 per-axis accelerometer clipping mask (bits 0, 1, 2 for X, Y, Z). Other sensors use the original PX4 sample types and setters. `read_estimate()` returns local NED kinematics, the body-FRD-to-NED quaternion, the IMU and fusion clocks, validity flags and the result of this frame's update. Call `euler_rad()` for Euler angles. [Coordinate conventions](../README.md#coordinate-frames-and-units)

### PX4 build headers

`px4_stubs` replaces headers that the PX4 build provides: `px4_platform_common/defines.h` and `log.h`, and the `estimator_aid_source1d/2d/3d` message structures that PX4 generates from its message definitions. The estimator stores its aid-source diagnostics in these structures. The PX4 sources include them unchanged.

## Link from CMake

```cmake
cmake_minimum_required(VERSION 3.18)
project(my_app LANGUAGES CXX)
add_subdirectory(third_party/ekf2)
add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE ekf2_standalone::core)
```

Copy `ekf2` to `third_party/ekf2` in this example. The target propagates the EKF feature definitions, compiler options and include directories.

CMake checks the 136 PX4 files against PX4 commit `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`. The other PX4 sources are compiled in place. `estimator_interface.cpp` is compiled from a changed copy in `<build>/ekf2/patched`, in which the destructor releases its system flag ring buffer. [Build rules](CMakeLists.txt) · [PX4 file manifest](SHA256SUMS) · [License](px4_ekf2/LICENSE)

## Optional uORB publications

Link `ekf2_standalone::uorb` (also available as `PX4::ekf2_uorb`) for synchronous callbacks. Linking only `ekf2_standalone::core` builds no publication code. The caller owns the filter, sink and publisher. Copy messages you need to keep after the callback returns.

```cpp
#include <ekf2_standalone.hpp>
#include <px4_ekf2/uorb.hpp>

struct Sink final : px4_ekf2::UorbSink {
    void publish(const vehicle_local_position_s &position) override
    {
        // Consume position.x, position.y and position.z here.
    }
};

void run(Ekf &filter, const std::vector<estimator::imuSample> &frames)
{
    Sink sink;
    px4_ekf2::UorbPublisher publisher(filter, sink);
    for (const auto &imu : frames) {
        filter.setIMUData(imu);
        publisher.PublishAttitude(imu.time_us);
        // Submit the aiding data for this frame here.
        if (filter.update()) {
            publisher.PublishLocalPosition(imu.time_us);
            publisher.PublishStatusFlags(imu.time_us);
        }
    }
}
```

For all [replay topics](../replay/OUTPUTS.md#detailed-output), include `<px4_ekf2/replay_publications.hpp>`, derive the sink from `px4_ekf2::ReplaySink` and use `px4_ekf2::ReplayPublisher`. Call `PublishAttitude(t)` after IMU ingestion and `PublishUpdate(t)` once per successful update. The latter includes local position and status flags. Keep only one publisher per filter. Publication consumes the velocity derivative and angular rate accumulators and clears reported information events, following PX4's publication timing.
