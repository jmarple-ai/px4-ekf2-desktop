import math
import os
from dataclasses import dataclass

import numpy as np

from samples import (
    AirspeedSample,
    BaroSample,
    FlowSample,
    GpsSample,
    LandSample,
    MagSample,
    RangeSample,
    StatusSample,
    VisionSample,
)

FLAG_TIMEOUT_US = 3_000_000
FLOW_RANGE_DELAY_US = 1_000_000


def value_text(value):
    if isinstance(value, str):
        return value
    if isinstance(value, bool):
        return "1" if value else "0"
    if isinstance(value, (int, np.float32)):
        return str(value)
    if isinstance(value, float):
        return repr(value)
    raise TypeError(f"Cannot write {type(value).__name__} to the input file")


class InputFileWriter:
    def __init__(self, path):
        self.file = open(path, "w", encoding="ascii", newline="\n")
        self.aiding_lines = 0

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.file.close()

    def line(self, line_type, *values):
        if line_type not in ("param", "imu"):
            self.aiding_lines += 1
        texts = [line_type]
        for value in values:
            if isinstance(value, list):
                texts.extend(value_text(v) for v in value)
            else:
                texts.append(value_text(value))
        self.file.write(",".join(texts) + "\n")


@dataclass
class VehicleState:
    land_time_us: int = 0
    status_time_us: int = 0
    range_time_us: int = 0
    armed: bool = False
    landed: bool = False
    at_rest: bool = False
    ground_effect: bool = False
    fixed_wing: bool = False
    tailsitter: bool = False

    def system_flags(self, time_us):
        in_air, at_rest, ground_effect, fixed_wing = True, False, False, False
        if self.status_time_us and time_us < self.status_time_us + FLAG_TIMEOUT_US:
            in_air, fixed_wing = self.armed, self.fixed_wing
        if self.land_time_us and time_us < self.land_time_us + FLAG_TIMEOUT_US:
            in_air, at_rest, ground_effect = not self.landed, self.at_rest, self.ground_effect
        return in_air, at_rest, ground_effect, fixed_wing, self.tailsitter


def write_aid(out, state, aid):
    s = aid.sample
    if isinstance(s, BaroSample):
        out.line("baro", s.time_us, s.height_m, s.reset, s.air_density)
    elif isinstance(s, MagSample):
        out.line("mag", s.time_us, s.field_gauss, s.reset)
    elif isinstance(s, GpsSample):
        out.line(
            "gps", s.time_us, s.latitude_deg, s.longitude_deg, s.altitude_m,
            s.velocity_ned, s.horizontal_accuracy, s.vertical_accuracy, s.speed_accuracy, s.fix_type, s.satellites,
            s.pdop, s.yaw, s.yaw_accuracy, s.yaw_offset, s.spoofed,
        )
    elif isinstance(s, VisionSample):
        out.line(
            "vision", s.time_us, s.position, s.velocity, s.quaternion, s.position_variance, s.velocity_variance,
            s.orientation_variance, s.position_frame, s.velocity_frame, s.reset_counter, s.quality,
        )
    elif isinstance(s, RangeSample):
        out.line("range", s.time_us, s.distance_m, s.quality, s.min_distance_m, s.max_distance_m)
        state.range_time_us = aid.publish_us
    elif isinstance(s, AirspeedSample):
        out.line("airspeed", s.time_us, s.true_airspeed, s.eas2tas, s.synthetic)
    elif isinstance(s, FlowSample):
        out.line(
            "flow", s.time_us, s.flow_rate, s.gyro_rate, s.quality, s.max_flow_rate, s.min_ground_distance_m,
            s.max_ground_distance_m,
        )
        if math.isfinite(s.distance_m) and aid.publish_us > state.range_time_us + FLOW_RANGE_DELAY_US:
            out.line(
                "range", s.distance_time_us, s.distance_m, int(s.quality * 100 / 255), s.min_ground_distance_m,
                s.max_ground_distance_m,
            )


def update_vehicle_state(state, sample):
    if isinstance(sample, LandSample):
        state.land_time_us = sample.time_us
        state.landed, state.at_rest, state.ground_effect = sample.landed, sample.at_rest, sample.ground_effect
    else:
        state.status_time_us = sample.time_us
        state.armed, state.fixed_wing = sample.armed, sample.fixed_wing
        state.tailsitter = state.tailsitter or sample.tailsitter


def imu_float_texts(frames):
    rows = [
        [frame.delta_angle_dt_s, *frame.delta_angle_rad, frame.delta_velocity_dt_s, *frame.delta_velocity_m_s]
        for frame in frames
    ]
    return np.array(rows, dtype=np.float32).astype(str).tolist()


def write_input_file(path, plan, logged_parameters):
    parent = os.path.dirname(path)
    if parent:
        os.makedirs(parent, exist_ok=True)
    with InputFileWriter(path) as out:
        for name in sorted(logged_parameters):
            if name.startswith("EKF2_"):
                out.line("param", name, float(logged_parameters[name]))
        state = VehicleState()
        aids = iter(plan.aids)
        aid = next(aids, None)
        for frame, float_texts in zip(plan.imu_frames, imu_float_texts(plan.imu_frames)):
            out.line(
                "imu", frame.sample_us, *float_texts, frame.accel_clipping_mask, frame.reset_gyro_bias,
                frame.reset_accel_bias,
            )
            state_changed = False
            while aid is not None and aid.publish_us <= frame.publish_us:
                if isinstance(aid.sample, (LandSample, StatusSample)):
                    update_vehicle_state(state, aid.sample)
                    state_changed = True
                else:
                    write_aid(out, state, aid)
                aid = next(aids, None)
            if state_changed:
                out.line("flags", frame.sample_us, *state.system_flags(frame.sample_us))
    return out.aiding_lines
