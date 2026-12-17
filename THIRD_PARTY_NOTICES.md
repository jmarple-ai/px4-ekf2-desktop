# Third-party notices

The project's own code is licensed under the [BSD 3-Clause License](LICENSE). The directories and files below contain third-party code under their own licenses.

| Path | Component | License |
|---|---|---|
| [ekf2/uorb](ekf2/uorb) | PX4 message definitions, generated headers and publication routines adapted from [PX4-Autopilot v1.17.0 EKF2.cpp](https://github.com/PX4/PX4-Autopilot/blob/v1.17.0/src/modules/ekf2/EKF2.cpp) | BSD 3-Clause, PX4 Development Team. [LICENSE](ekf2/px4_ekf2/LICENSE) |
| [ekf2/px4_ekf2](ekf2/px4_ekf2) | PX4-Autopilot v1.17.0 EKF2 module, the libraries it uses (matrix, mathlib, geo, atmosphere, lat_lon_alt, world_magnetic_model) and the `EstimatorAidSource1d/2d/3d` message definitions | BSD 3-Clause, PX4 Development Team. [LICENSE](ekf2/px4_ekf2/LICENSE) |
| [ekf2/parameter_definitions.inc](ekf2/parameter_definitions.inc), [ekf2/ekf2-v1.17.0-template.ini](ekf2/ekf2-v1.17.0-template.ini) | PX4-Autopilot v1.17.0 EKF2 parameter names, defaults, ranges and descriptions | BSD 3-Clause, PX4 Development Team. [LICENSE](ekf2/px4_ekf2/LICENSE) |

The Windows release ZIP also contains the Microsoft Visual C++ runtime files `msvcp140.dll`, `vcruntime140.dll` and `vcruntime140_1.dll` in `bin`, redistributed under the Microsoft Visual Studio license terms.

This project is not affiliated with or endorsed by the PX4 project or the Dronecode Foundation. PX4 is a trademark of the Dronecode Foundation.
