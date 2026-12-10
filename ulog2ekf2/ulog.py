import enum

import numpy as np
from pyulog import ULog
from pyulog.core import ULogException

RELEASE_TAG = "v1.17.0"
RELEASE_COMMIT = "d6f12ad1c4f70ad3230afd7d86e971421e02fef4"
SDLOG_PROFILE_ESTIMATOR_REPLAY = 2

TOPIC_FIELDS = {
    "ekf2_timestamps": {
        "timestamp": "uint64_t",
        "airspeed_timestamp_rel": "int16_t",
        "airspeed_validated_timestamp_rel": "int16_t",
        "distance_sensor_timestamp_rel": "int16_t",
        "optical_flow_timestamp_rel": "int16_t",
        "vehicle_air_data_timestamp_rel": "int16_t",
        "vehicle_magnetometer_timestamp_rel": "int16_t",
        "visual_odometry_timestamp_rel": "int16_t",
    },
    "sensor_combined": {
        "timestamp": "uint64_t",
        "gyro_rad": "float[3]",
        "gyro_integral_dt": "uint32_t",
        "accelerometer_m_s2": "float[3]",
        "accelerometer_integral_dt": "uint32_t",
        "accelerometer_clipping": "uint8_t",
        "accel_calibration_count": "uint8_t",
        "gyro_calibration_count": "uint8_t",
    },
    "sensor_selection": {"timestamp": "uint64_t", "accel_device_id": "uint32_t", "gyro_device_id": "uint32_t"},
    "airspeed": {
        "timestamp": "uint64_t",
        "timestamp_sample": "uint64_t",
        "indicated_airspeed_m_s": "float",
        "true_airspeed_m_s": "float",
    },
    "vehicle_air_data": {
        "timestamp": "uint64_t",
        "timestamp_sample": "uint64_t",
        "baro_device_id": "uint32_t",
        "baro_alt_meter": "float",
        "rho": "float",
        "calibration_count": "uint8_t",
    },
    "vehicle_magnetometer": {
        "timestamp": "uint64_t",
        "timestamp_sample": "uint64_t",
        "device_id": "uint32_t",
        "magnetometer_ga": "float[3]",
        "calibration_count": "uint8_t",
    },
    "vehicle_gps_position": {
        "timestamp": "uint64_t",
        "latitude_deg": "double",
        "longitude_deg": "double",
        "altitude_msl_m": "double",
        "s_variance_m_s": "float",
        "fix_type": "uint8_t",
        "eph": "float",
        "epv": "float",
        "hdop": "float",
        "vdop": "float",
        "spoofing_state": "uint8_t",
        "vel_n_m_s": "float",
        "vel_e_m_s": "float",
        "vel_d_m_s": "float",
        "vel_ned_valid": "bool",
        "satellites_used": "uint8_t",
        "heading": "float",
        "heading_offset": "float",
        "heading_accuracy": "float",
    },
    "vehicle_land_detected": {"timestamp": "uint64_t", "landed": "bool", "in_ground_effect": "bool", "at_rest": "bool"},
    "vehicle_status": {
        "timestamp": "uint64_t",
        "arming_state": "uint8_t",
        "vehicle_type": "uint8_t",
        "is_vtol_tailsitter": "bool",
    },
    "vehicle_visual_odometry": {
        "timestamp": "uint64_t",
        "timestamp_sample": "uint64_t",
        "pose_frame": "uint8_t",
        "position": "float[3]",
        "q": "float[4]",
        "velocity_frame": "uint8_t",
        "velocity": "float[3]",
        "position_variance": "float[3]",
        "orientation_variance": "float[3]",
        "velocity_variance": "float[3]",
        "reset_counter": "uint8_t",
        "quality": "int8_t",
    },
    "distance_sensor": {
        "timestamp": "uint64_t",
        "min_distance": "float",
        "max_distance": "float",
        "current_distance": "float",
        "signal_quality": "int8_t",
        "orientation": "uint8_t",
    },
    "airspeed_validated": {
        "timestamp": "uint64_t",
        "calibrated_airspeed_m_s": "float",
        "true_airspeed_m_s": "float",
        "airspeed_source": "int8_t",
    },
    "vehicle_optical_flow": {
        "timestamp": "uint64_t",
        "timestamp_sample": "uint64_t",
        "pixel_flow": "float[2]",
        "delta_angle": "float[3]",
        "distance_m": "float",
        "integration_timespan_us": "uint32_t",
        "quality": "uint8_t",
        "max_flow_rate": "float",
        "min_ground_distance": "float",
        "max_ground_distance": "float",
    },
}

LOADED_TOPICS = sorted(set(TOPIC_FIELDS) | {"vehicle_imu", "aux_global_position"})


class InputMode(enum.Enum):
    SELECTED_SENSORS = enum.auto()
    RECORDED_SCHEDULE = enum.auto()
    MULTIPLE_SCHEDULES = enum.auto()


class Dataset:
    def __init__(self, data, field_types):
        self.name = data.name
        self.field_types = field_types
        release_fields = TOPIC_FIELDS.get(self.name, field_types)
        self.sample_time_field = "timestamp_sample" if "timestamp_sample" in release_fields else "timestamp"
        self.row_count = len(data.data["timestamp"])
        self._data = data.data
        self._columns = {}
        self._rows_by_time = []
        self.timestamps = []
        times = data.data["timestamp"]
        order = np.argsort(times, kind="stable")
        for row, time_us in zip(order.tolist(), times[order].tolist()):
            if time_us == 0:
                continue
            if self.timestamps and self.timestamps[-1] == time_us:
                self._rows_by_time[-1] = row
            else:
                self._rows_by_time.append(row)
                self.timestamps.append(time_us)

    def column(self, field):
        values = self._columns.get(field)
        if values is None:
            values = self._data[field][self._rows_by_time].astype(np.float64).tolist()
            self._columns[field] = values
        return values

    def value(self, index, field, fallback=0.0):
        if field.split("[")[0] not in self.field_types:
            return fallback
        return self.column(field)[index]

    def changed(self, index, field):
        return index > 0 and self.value(index, field) != self.value(index - 1, field)


class Log:
    def __init__(self, path):
        try:
            ulog = ULog(path, LOADED_TOPICS)
        except OSError as e:
            raise RuntimeError(f"Cannot read ULog: {path}") from e
        except ULogException as e:
            raise RuntimeError(f"Invalid ULog: {e}") from e
        self.initial_parameters = ulog.initial_parameters
        self.release_word = ulog.msg_info_dict.get("ver_sw_release", 0)
        self.git_commit = str(ulog.msg_info_dict.get("ver_sw", ""))
        datasets = {}
        for data in ulog.data_list:
            field_types = {
                name: f"{kind}[{size}]" if size > 0 else kind
                for kind, size, name in ulog.message_formats[data.name].fields
            }
            datasets[(data.name, data.multi_id)] = Dataset(data, field_types)
        self.datasets = dict(sorted(datasets.items()))
        self.input_mode = self._input_mode()
        self.notes = []
        if ulog.dropouts:
            self.notes.append(f"The ULog contains {len(ulog.dropouts)} logging dropouts.")
        if ulog.file_corruption:
            self.notes.append("The ULog reader detected data corruption.")
        if any(name.startswith("EKF2_") for _, name, _ in ulog.changed_parameters):
            self.notes.append("EKF2 parameters changed during logging. The input file holds their initial values.")

    def _input_mode(self):
        profile = int(self.initial_parameters.get("SDLOG_PROFILE", 0))
        schedule = self.datasets.get(("ekf2_timestamps", 0))
        if not (profile & SDLOG_PROFILE_ESTIMATOR_REPLAY and schedule is not None and schedule.timestamps):
            return InputMode.SELECTED_SENSORS
        has_other_schedule = any(name == "ekf2_timestamps" and instance > 0 for name, instance in self.datasets)
        if has_other_schedule:
            return InputMode.MULTIPLE_SCHEDULES
        return InputMode.RECORDED_SCHEDULE

    def has_recorded_schedule(self):
        return self.input_mode == InputMode.RECORDED_SCHEDULE

    def identify_release(self, requested):
        if requested:
            if requested != RELEASE_TAG:
                raise RuntimeError(f"The only supported release is {RELEASE_TAG}.")
            return requested
        word = self.release_word
        matches_version = f"v{word >> 24}.{(word >> 16) & 0xFF}.{(word >> 8) & 0xFF}" == RELEASE_TAG
        is_release_build = (word & 0xFF) == 0xFF
        git = self.git_commit.lower()
        if git == RELEASE_COMMIT:
            if not word or (matches_version and (is_release_build or self.input_mode == InputMode.SELECTED_SENSORS)):
                return RELEASE_TAG
            raise RuntimeError(
                "Release version and Git commit conflict. "
                f"Specify --release {RELEASE_TAG} to read it as PX4 {RELEASE_TAG}."
            )
        if matches_version and is_release_build and "dirty" not in git:
            return RELEASE_TAG
        raise RuntimeError(
            f"The ULog does not identify PX4 {RELEASE_TAG}. "
            f"For a build based on {RELEASE_TAG}, specify --release {RELEASE_TAG}."
        )
