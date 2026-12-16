import math
from dataclasses import dataclass, field, fields
from typing import List

import numpy as np

Float32 = np.float32

FLOAT_EPSILON = float(np.finfo(np.float32).eps)
ROTATION_DOWNWARD_FACING = 25
ARMING_STATE_ARMED = 2
VEHICLE_TYPE_FIXED_WING = 2
SPOOFING_STATE_MULTIPLE = 3
AIRSPEED_SOURCE_SYNTHETIC = 4
POSE_FRAMES = (1, 2)
VELOCITY_FRAMES = (1, 2, 3)
QUATERNION_TOLERANCE = 1e-5
MAX_ACCEL_CLIPPING_MASK = 7


def all_finite(values):
    return all(math.isfinite(v) for v in values)


def wrap_pi(angle):
    return angle - 2 * math.pi * math.floor((angle + math.pi) / (2 * math.pi))


@dataclass
class ConversionParameters:
    airspeed_scale: float = field(default=1.0, metadata={"px4": "ASPD_SCALE_1"})
    gps_yaw_offset_deg: float = field(default=0.0, metadata={"px4": "EKF2_GPS_YAW_OFF"})
    ev_noise_mode: float = field(default=0.0, metadata={"px4": "EKF2_EV_NOISE_MD"})
    ev_position_noise: float = field(default=0.1, metadata={"px4": "EKF2_EVP_NOISE"})
    ev_velocity_noise: float = field(default=0.1, metadata={"px4": "EKF2_EVV_NOISE"})
    ev_angle_noise: float = field(default=0.1, metadata={"px4": "EKF2_EVA_NOISE"})
    airspeed_threshold: float = field(default=0.0, metadata={"px4": "EKF2_ARSP_THR"})

    @classmethod
    def from_log(cls, parameters, minor=17):
        logged = {f.name: parameters[f.metadata["px4"]] for f in fields(cls) if f.metadata["px4"] in parameters}
        if minor <= 12:
            logged["airspeed_scale"] = parameters.get("ASPD_SCALE", 1.0) if minor == 12 else 1.0
        return cls(**logged)


class Sample:
    def __post_init__(self):
        for f in fields(self):
            if f.type is Float32:
                setattr(self, f.name, Float32(getattr(self, f.name)))
            elif f.type == List[Float32]:
                setattr(self, f.name, [Float32(x) for x in getattr(self, f.name)])


@dataclass
class BaroSample(Sample):
    time_us: int
    height_m: Float32
    reset: bool
    air_density: Float32


@dataclass
class MagSample(Sample):
    time_us: int
    field_gauss: List[Float32]
    reset: bool


@dataclass
class GpsSample(Sample):
    time_us: int
    latitude_deg: float
    longitude_deg: float
    altitude_m: Float32
    velocity_ned: List[Float32]
    horizontal_accuracy: Float32
    vertical_accuracy: Float32
    speed_accuracy: Float32
    fix_type: int
    satellites: int
    pdop: Float32
    yaw: Float32
    yaw_accuracy: Float32
    yaw_offset: Float32
    spoofed: bool


@dataclass
class VisionSample(Sample):
    time_us: int
    position: List[Float32]
    velocity: List[Float32]
    quaternion: List[Float32]
    position_variance: List[Float32]
    velocity_variance: List[Float32]
    orientation_variance: List[Float32]
    position_frame: int
    velocity_frame: int
    reset_counter: int
    quality: int


@dataclass
class RangeSample(Sample):
    time_us: int
    distance_m: Float32
    quality: int
    min_distance_m: Float32
    max_distance_m: Float32


@dataclass
class AirspeedSample(Sample):
    time_us: int
    true_airspeed: Float32
    eas2tas: Float32
    synthetic: bool


@dataclass
class FlowSample(Sample):
    time_us: int
    flow_rate: List[Float32]
    gyro_rate: List[Float32]
    quality: int
    max_flow_rate: Float32
    min_ground_distance_m: Float32
    max_ground_distance_m: Float32
    distance_m: Float32
    distance_time_us: int


@dataclass
class LandSample(Sample):
    time_us: int
    landed: bool
    at_rest: bool
    ground_effect: bool


@dataclass
class StatusSample(Sample):
    time_us: int
    armed: bool
    fixed_wing: bool
    tailsitter: bool


SAME_TIME_PRIORITY = {
    sample_type: priority
    for priority, sample_type in enumerate(
        [
            AirspeedSample, BaroSample, VisionSample, FlowSample, GpsSample, MagSample, RangeSample, StatusSample,
            LandSample,
        ]
    )
}


@dataclass
class Reading:
    dataset: object
    index: int
    sample_us: int
    sensor_time: bool

    def get(self, field, fallback=0.0):
        return self.dataset.value(self.index, field, fallback)

    def vector(self, field, size=3):
        return [self.get(f"{field}[{i}]") for i in range(size)]

    def changed(self, field):
        return self.dataset.changed(self.index, field)


def air_data(reading, parameters):
    height = reading.get("baro_alt_meter")
    if not math.isfinite(height):
        return None
    reset = reading.changed("baro_device_id") or reading.changed("calibration_count")
    return BaroSample(reading.sample_us, height, reset, reading.get("rho", math.nan))


def magnetometer(reading, parameters):
    field = reading.vector("magnetometer_ga")
    if not all_finite(field):
        return None
    reset = reading.changed("device_id") or reading.changed("calibration_count")
    return MagSample(reading.sample_us, field, reset)


def gps(reading, parameters):
    publish_us = reading.dataset.timestamps[reading.index]
    sample_us = publish_us
    if reading.sensor_time:
        logged_sample_us = int(reading.get("timestamp_sample"))
        if logged_sample_us > 0:
            sample_us = logged_sample_us
    minor = reading.dataset.preset.minor
    if minor >= 15:
        latitude, longitude = reading.get("latitude_deg"), reading.get("longitude_deg")
        altitude = reading.get("altitude_msl_m")
    else:
        latitude, longitude = reading.get("lat") * 1e-7, reading.get("lon") * 1e-7
        altitude = reading.get("alt") * 1e-3
    velocity = [reading.get("vel_n_m_s"), reading.get("vel_e_m_s"), reading.get("vel_d_m_s")]
    eph, epv, speed_accuracy = reading.get("eph"), reading.get("epv"), reading.get("s_variance_m_s")
    fix_type, satellites = reading.get("fix_type"), reading.get("satellites_used")
    pdop = 0.0
    if minor >= 11 and reading.dataset.name != "ekf_gps_position":
        pdop = math.hypot(reading.get("hdop"), reading.get("vdop"))
    values = [latitude, longitude, altitude, *velocity, eph, epv, speed_accuracy, fix_type, satellites, pdop]
    if not all_finite(values) or reading.get("vel_ned_valid") == 0:
        return None
    if abs(latitude) > 90 or abs(longitude) > 180 or eph < 0 or epv < 0 or speed_accuracy < 0:
        return None
    yaw, yaw_offset = reading.get("heading", math.nan), reading.get("heading_offset", math.nan)
    offset_deg = parameters.gps_yaw_offset_deg
    if math.isfinite(offset_deg) and offset_deg != 0 and math.isfinite(yaw) and not math.isfinite(yaw_offset):
        yaw_offset = wrap_pi(offset_deg * math.pi / 180)
        yaw = wrap_pi(yaw - yaw_offset)
    return GpsSample(
        sample_us, latitude, longitude, altitude, velocity, eph, epv, speed_accuracy, int(fix_type), int(satellites),
        pdop, yaw, reading.get("heading_accuracy", math.nan), yaw_offset,
        reading.get("spoofing_state") == SPOOFING_STATE_MULTIPLE,
    )


def land_detected(reading, parameters):
    return LandSample(
        reading.sample_us,
        reading.get("landed") != 0,
        reading.get("at_rest") != 0,
        reading.get("in_ground_effect") != 0,
    )


def vehicle_status(reading, parameters):
    return StatusSample(
        reading.sample_us,
        reading.get("arming_state") == ARMING_STATE_ARMED,
        (reading.get("vehicle_type") == VEHICLE_TYPE_FIXED_WING if reading.dataset.preset.minor >= 10
         else reading.get("is_rotary_wing") == 0),
        reading.get("is_vtol_tailsitter") != 0,
    )


def unit_quaternion(q):
    norm = math.sqrt(sum(x * x for x in q))
    if all(abs(x) <= 1 + QUATERNION_TOLERANCE for x in q) and abs(norm - 1) <= QUATERNION_TOLERANCE:
        return [x / norm for x in q]
    return None


def vision_variance(logged, sigma, use_logged):
    if use_logged and all_finite(logged):
        return [max(x, sigma * sigma) for x in logged]
    return [sigma * sigma] * len(logged)


def visual_odometry(reading, parameters):
    minor = reading.dataset.preset.minor
    if minor >= 14:
        position, velocity = reading.vector("position"), reading.vector("velocity")
        pose_frame, velocity_frame = reading.get("pose_frame"), reading.get("velocity_frame")
        pos_var = reading.vector("position_variance")
        vel_var = reading.vector("velocity_variance")
        ori_var = reading.vector("orientation_variance")
    else:
        position = [reading.get(k) for k in "xyz"]
        velocity = [reading.get("v" + k) for k in "xyz"]
        pos_var = [reading.get(f"pose_covariance[{i}]") for i in (0, 6, 11)]
        vel_var = [reading.get(f"velocity_covariance[{i}]") for i in (0, 6, 11)]
        ori_var = [reading.get(f"pose_covariance[{i}]") for i in (15, 18, 20)]
        local = reading.get("local_frame")
        if minor >= 11:
            pose_frame = {0: 1, 1: 2}.get(local, 0)
            velocity_frame = {0: 1, 1: 2, 3: 3}.get(reading.get("velocity_frame"), 0)
        else:
            # The old ENU code applies only to linear vectors. q and covariance use NED.
            if local == 1:
                for vector in (position, velocity):
                    vector[:] = [vector[1], vector[0], -vector[2]]
            pose_frame = velocity_frame = 1 if local in (0, 1) else 0
    position_valid = all_finite(position) and pose_frame in POSE_FRAMES
    velocity_valid = all_finite(velocity) and velocity_frame in VELOCITY_FRAMES
    quaternion = unit_quaternion(reading.vector("q", 4))
    quality = reading.get("quality")
    if not (position_valid or velocity_valid or quaternion is not None) or not -1 <= quality <= 100:
        return None
    use_logged = parameters.ev_noise_mode == 0
    return VisionSample(
        reading.sample_us,
        position if position_valid else [math.nan] * 3,
        velocity if velocity_valid else [math.nan] * 3,
        quaternion if quaternion is not None else [math.nan] * 4,
        vision_variance(pos_var, parameters.ev_position_noise, use_logged),
        vision_variance(vel_var, parameters.ev_velocity_noise, use_logged),
        vision_variance(ori_var, parameters.ev_angle_noise, use_logged),
        int(pose_frame - 1) if position_valid else 1,
        int(velocity_frame - 1) if velocity_valid else 1,
        int(reading.get("reset_counter")),
        int(quality),
    )


def distance_sensor(reading, parameters):
    distance, quality = reading.get("current_distance"), reading.get("signal_quality", -1)
    min_distance, max_distance = reading.get("min_distance"), reading.get("max_distance")
    if not all_finite([distance, min_distance, max_distance]) or not -1 <= quality <= 100:
        return None
    if reading.get("orientation") != ROTATION_DOWNWARD_FACING:
        return None
    return RangeSample(reading.sample_us, distance, int(quality), min_distance, max_distance)


def airspeed(reading, parameters):
    true_airspeed, indicated_airspeed = reading.get("true_airspeed_m_s"), reading.get("indicated_airspeed_m_s")
    if not all_finite([true_airspeed, indicated_airspeed]) or indicated_airspeed <= 0:
        return None
    scaled = true_airspeed * parameters.airspeed_scale
    if reading.dataset.preset.minor <= 12 and not (FLOAT_EPSILON < parameters.airspeed_threshold < scaled):
        return None
    return AirspeedSample(reading.sample_us, scaled, true_airspeed / indicated_airspeed, False)


def airspeed_validated(reading, parameters):
    true_airspeed, calibrated_airspeed = reading.get("true_airspeed_m_s"), reading.get("calibrated_airspeed_m_s")
    minor = reading.dataset.preset.minor
    source = reading.get("airspeed_source" if minor >= 17 else "selected_airspeed_index")
    if not math.isfinite(true_airspeed) or (source <= 0 and minor != 13):
        return None
    if minor <= 15 and not (math.isfinite(calibrated_airspeed) and calibrated_airspeed > 0):
        return None
    if math.isfinite(calibrated_airspeed) and calibrated_airspeed > FLOAT_EPSILON:
        eas2tas = true_airspeed / calibrated_airspeed
    else:
        eas2tas = 1.0
    return AirspeedSample(reading.sample_us, true_airspeed, eas2tas, minor >= 17 and source == AIRSPEED_SOURCE_SYNTHETIC)


def optical_flow(reading, parameters):
    if reading.dataset.preset.minor >= 14:
        dt_us = reading.get("integration_timespan_us")
        pixels, rotation = reading.vector("pixel_flow", 2), reading.vector("delta_angle")
        distance = reading.get("distance_m", math.nan)
    else:
        dt_us = reading.get("integration_timespan")
        pixels = [reading.get(f"pixel_flow_{axis}_integral") for axis in "xy"]
        rotation = [reading.get(f"gyro_{axis}_rate_integral") for axis in "xyz"]
        distance = math.nan
    quality = reading.get("quality")
    scale = -1e6 / dt_us if dt_us > 0 else 0
    flow_rate = [x * scale for x in pixels]
    gyro_rate = [x * scale for x in rotation]
    if not all_finite(flow_rate) or not 0 <= dt_us < 1e6 or (dt_us == 0 and quality != 0):
        return None
    sample_us = reading.sample_us
    return FlowSample(
        sample_us - math.floor(dt_us / 2), flow_rate, gyro_rate, int(quality), reading.get("max_flow_rate"),
        reading.get("min_ground_distance"), reading.get("max_ground_distance"), distance,
        max(sample_us, 0),
    )


CONVERTERS = {
    "vehicle_air_data": air_data,
    "vehicle_magnetometer": magnetometer,
    "vehicle_gps_position": gps,
    "ekf_gps_position": gps,
    "vehicle_land_detected": land_detected,
    "vehicle_status": vehicle_status,
    "vehicle_visual_odometry": visual_odometry,
    "distance_sensor": distance_sensor,
    "airspeed": airspeed,
    "airspeed_validated": airspeed_validated,
    "vehicle_optical_flow": optical_flow,
    "optical_flow": optical_flow,
}


@dataclass
class Aid:
    publish_us: int
    sample: object


def read_aid(dataset, index, parameters, sensor_time=False):
    publish_us = dataset.timestamps[index]
    sample_us = int(dataset.value(index, dataset.sample_time_field))
    if sensor_time and sample_us <= 0:
        sample_us = publish_us
    sample = CONVERTERS[dataset.name](Reading(dataset, index, sample_us, sensor_time), parameters)
    if sample is None or sample.time_us <= 0:
        return None
    return Aid(publish_us, sample)


@dataclass
class ImuFrame:
    publish_us: int
    sample_us: int
    delta_angle_dt_s: float
    delta_angle_rad: List[float]
    delta_velocity_dt_s: float
    delta_velocity_m_s: List[float]
    accel_clipping_mask: int
    reset_gyro_bias: bool
    reset_accel_bias: bool


@dataclass
class Plan:
    source_frame_count: int
    imu_frames: List[ImuFrame] = field(default_factory=list)
    aids: List[Aid] = field(default_factory=list)
    notes: List[str] = field(default_factory=list)


def sort_aids(aids):
    aids.sort(key=lambda aid: (aid.publish_us, SAME_TIME_PRIORITY[type(aid.sample)]))


def read_imu_frame(imu, index):
    publish_us = imu.timestamps[index]
    if imu.name == "vehicle_imu":
        sample_us = int(imu.value(index, "timestamp_sample", float(publish_us)))
        delta_angle_dt_s = imu.value(index, "delta_angle_dt") * 1e-6
        delta_velocity_dt_s = imu.value(index, "delta_velocity_dt") * 1e-6
        delta_angle = [imu.value(index, f"delta_angle[{i}]") for i in range(3)]
        delta_velocity = [imu.value(index, f"delta_velocity[{i}]") for i in range(3)]
        clipping = imu.value(index, "delta_velocity_clipping")
    else:
        sample_us = publish_us
        delta_angle_dt_s = imu.value(index, "gyro_integral_dt") * 1e-6
        delta_velocity_dt_s = imu.value(index, "accelerometer_integral_dt") * 1e-6
        delta_angle = [imu.value(index, f"gyro_rad[{i}]") * delta_angle_dt_s for i in range(3)]
        delta_velocity = [imu.value(index, f"accelerometer_m_s2[{i}]") * delta_velocity_dt_s for i in range(3)]
        clipping = imu.value(index, "accelerometer_clipping")
    if not 0 <= clipping <= MAX_ACCEL_CLIPPING_MASK:
        return None
    if not (all_finite(delta_angle) and all_finite(delta_velocity)):
        return None
    if not (0 < delta_angle_dt_s <= 1 and 0 < delta_velocity_dt_s <= 1):
        return None
    return ImuFrame(
        publish_us, sample_us, delta_angle_dt_s, delta_angle, delta_velocity_dt_s, delta_velocity, int(clipping),
        imu.changed(index, "gyro_calibration_count") or imu.changed(index, "gyro_device_id"),
        imu.changed(index, "accel_calibration_count") or imu.changed(index, "accel_device_id"),
    )
