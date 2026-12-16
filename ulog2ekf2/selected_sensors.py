import bisect
from dataclasses import dataclass, field
from typing import List, Optional

import numpy as np

from samples import ROTATION_DOWNWARD_FACING, Plan, read_aid, read_imu_frame, sort_aids
from ulog import InputMode

VEHICLE_STATE_TOPICS = ["vehicle_status", "vehicle_land_detected"]

SENSOR_GROUPS = [
    ("imu", "IMU", ["sensor_combined", "vehicle_imu"]),
    ("gps", "GPS", ["vehicle_gps_position", "ekf_gps_position"]),
    ("baro", "Barometer", ["vehicle_air_data"]),
    ("mag", "Magnetometer", ["vehicle_magnetometer"]),
    ("airspeed", "Airspeed", ["airspeed_validated", "airspeed"]),
    ("range", "Rangefinder", ["distance_sensor"]),
    ("flow", "Optical flow", ["vehicle_optical_flow", "optical_flow"]),
    ("vision", "External vision", ["vehicle_visual_odometry"]),
]

IMU_DEVICE_TYPES = {
    0x11: "LSM303D", 0x14: "SIM", 0x21: "MPU6000", 0x22: "L3GD20", 0x24: "MPU9250", 0x25: "ICM20649",
    0x26: "ICM42688P", 0x27: "ICM40609D", 0x28: "ICM20948", 0x29: "ICM42605", 0x2A: "ICM42670P",
    0x2B: "IIM42652", 0x2C: "IAM20680HP", 0x2D: "ICM42686P", 0x2E: "IIM42653", 0x33: "MPU6050",
    0x34: "ICM45686", 0x35: "MPU6050", 0x36: "MPU6500", 0x37: "BMI270", 0x38: "ICM20602", 0x3A: "ICM20608G",
    0x3C: "ICM20689", 0x41: "BMI055", 0x42: "BMI055", 0x44: "ST_LSM9DS1_AG", 0x52: "FXOS8701C",
    0x54: "FXAS2100C", 0x57: "ADIS16448", 0x58: "ADIS16470", 0x59: "ADIS16477", 0x5A: "ADIS16507",
    0x5B: "SCH16T", 0x61: "LSM303AGR", 0x63: "ADIS16497", 0x66: "BMI088", 0x6A: "BMI088", 0x6C: "BMI085",
    0x6D: "BMI085", 0x80: "UAVCAN", 0x86: "UAVCAN", 0x87: "UAVCAN",
}


def topic_id(name, instance):
    return f"{name}[{instance}]"


def parse_topic_id(text):
    name, _, instance = text.partition("[")
    return name, int(instance.rstrip("]"))


def imu_device_name(device_id):
    if not device_id:
        return ""
    return IMU_DEVICE_TYPES.get((device_id >> 16) & 0xFF, f"Device {device_id}")


def imu_label(dataset):
    if dataset.name == "sensor_combined":
        return "PX4 selected IMU"
    if dataset.name != "vehicle_imu":
        return ""
    accel = imu_device_name(int(dataset.value(0, "accel_device_id")))
    gyro = imu_device_name(int(dataset.value(0, "gyro_device_id")))
    if not accel or gyro == accel:
        return gyro
    if not gyro:
        return accel
    return f"Accel {accel} / Gyro {gyro}"


def recording_rate_hz(timestamps):
    if len(timestamps) < 2:
        return None
    return 1e6 / float(np.median(np.diff(timestamps)))


def unavailable_reason(dataset):
    name = dataset.name
    if name == "vehicle_imu":
        required = {"timestamp": "uint64_t", "delta_angle": "float[3]", "delta_velocity": "float[3]"}
        for field_name in ("delta_angle_dt", "delta_velocity_dt"):
            if dataset.field_types.get(field_name) not in ("uint16_t", "uint32_t"):
                return f"Missing or incompatible {field_name}"
    elif name in dataset.preset.fields:
        required = dataset.preset.fields[name]
    else:
        return "Unavailable for this release"
    for field_name, field_type in sorted(required.items()):
        if dataset.field_types.get(field_name) != field_type:
            return f"Missing or incompatible {field_name}"
    if name in ("sensor_combined", "vehicle_imu") and len(dataset.timestamps) < 2:
        return "At least two timestamps are required"
    if name == "distance_sensor" and ROTATION_DOWNWARD_FACING not in dataset.column("orientation"):
        return "EKF2 requires a downward-facing rangefinder"
    return ""


@dataclass
class SensorOption:
    topic_id: str
    device: str
    rate_hz: Optional[float]
    unavailable: str


@dataclass
class SensorGroup:
    key: str
    label: str
    options: List[SensorOption] = field(default_factory=list)
    selected: str = ""


def sensor_catalog(log):
    if log.has_recorded_schedule():
        return []
    catalog = []
    for key, label, topics in SENSOR_GROUPS:
        group = SensorGroup(key, label)
        if key == "gps" and log.preset.minor <= 11 and log.initial_parameters.get("EKF2_GPS_MASK", 0) > 0:
            topics = ["ekf_gps_position", "vehicle_gps_position"]
        if key == "imu" and log.input_mode == InputMode.MULTIPLE_SCHEDULES:
            topics = ["vehicle_imu", "sensor_combined"]
        for topic in topics:
            for (name, instance), dataset in log.datasets.items():
                if name != topic or not dataset.timestamps:
                    continue
                option = SensorOption(
                    topic_id(name, instance), imu_label(dataset), recording_rate_hz(dataset.timestamps),
                    unavailable_reason(dataset),
                )
                if not group.selected and not option.unavailable:
                    group.selected = option.topic_id
                group.options.append(option)
        catalog.append(group)
    return catalog


def chosen_datasets(log, requested):
    catalog = sensor_catalog(log)
    choices = {group.key: group.selected for group in catalog}
    for group_key, choice in sorted(requested.items()):
        if group_key not in choices:
            raise RuntimeError(f"Unknown sensor choice: {group_key}")
        choices[group_key] = choice
    if (log.preset.minor <= 11 and log.initial_parameters.get("EKF2_GPS_MASK", 0) > 0
            and ("vehicle_gps_position", 1) in log.datasets and "gps" not in requested
            and choices["gps"] != "ekf_gps_position[0]"):
        raise RuntimeError("Missing blended ekf_gps_position. Choose one GPS with --sensor gps=TOPIC[INSTANCE].")
    chosen = {}
    for group in catalog:
        choice = choices[group.key]
        if not choice:
            if group.key not in requested and group.options:
                details = ", ".join(f"{o.topic_id}: {o.unavailable}" for o in group.options)
                log.notes.append(f"No compatible {group.label} input for {log.preset.tag} ({details}).")
            continue
        if not any(option.topic_id == choice and not option.unavailable for option in group.options):
            raise RuntimeError(f"Unavailable {group.key} input: {choice}")
        chosen[group.key] = log.datasets[parse_topic_id(choice)]
    imu = chosen.pop("imu", None)
    if imu is None:
        raise RuntimeError("No usable IMU. Select an IMU with --sensor imu=TOPIC[INSTANCE].")
    aiding = list(chosen.values())
    for topic in VEHICLE_STATE_TOPICS:
        dataset = log.datasets.get((topic, 0))
        if dataset is not None and not unavailable_reason(dataset):
            aiding.append(dataset)
    return imu, aiding


def read_selected_imu(plan, imu):
    for index in range(len(imu.timestamps)):
        frame = read_imu_frame(imu, index)
        if frame is None:
            continue
        if not frame.sample_us:
            frame.sample_us = frame.publish_us
        if frame.sample_us > frame.publish_us:
            continue
        if plan.imu_frames and frame.sample_us <= plan.imu_frames[-1].sample_us:
            continue
        plan.imu_frames.append(frame)
    if len(plan.imu_frames) < 2:
        raise RuntimeError("The selected IMU has fewer than two valid, time-aligned frames.")


def add_selected_samples(plan, frame_times, dataset, parameters):
    if dataset.name in VEHICLE_STATE_TOPICS:
        first = max(bisect.bisect_right(dataset.timestamps, frame_times[0]) - 1, 0)
    else:
        first = bisect.bisect_left(dataset.timestamps, frame_times[0])
    frame = 0
    previous_frame = None
    for index in range(first, len(dataset.timestamps)):
        while frame < len(frame_times) and frame_times[frame] < dataset.timestamps[index]:
            frame += 1
        if frame == len(frame_times):
            break
        aid = read_aid(dataset, index, parameters, sensor_time=True)
        if aid is None or aid.sample.time_us > frame_times[frame]:
            continue
        aid.publish_us = frame_times[frame]
        if frame == previous_frame:
            plan.aids[-1] = aid
        else:
            plan.aids.append(aid)
            previous_frame = frame


def plan_from_selected_sensors(log, requested, parameters):
    imu, aiding = chosen_datasets(log, requested)
    plan = Plan(source_frame_count=imu.row_count)
    read_selected_imu(plan, imu)
    frame_times = [frame.publish_us for frame in plan.imu_frames]
    for dataset in aiding:
        add_selected_samples(plan, frame_times, dataset, parameters)
    sort_aids(plan.aids)
    return plan
