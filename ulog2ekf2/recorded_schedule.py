import bisect

from samples import ROTATION_DOWNWARD_FACING, Plan, read_aid, read_imu_frame, sort_aids

RELATIVE_TIMESTAMP_INVALID = 32767
RELATIVE_TIMESTAMP_UNIT_US = 100


def scheduled_topics(log, datasets):
    minor = log.preset.minor
    relative = {
        "airspeed_timestamp_rel": "airspeed",
        "distance_sensor_timestamp_rel": "distance_sensor",
        "optical_flow_timestamp_rel": "optical_flow" if minor <= 13 else "vehicle_optical_flow",
        "vehicle_air_data_timestamp_rel": "vehicle_air_data",
        "vehicle_magnetometer_timestamp_rel": "vehicle_magnetometer",
        "visual_odometry_timestamp_rel": "vehicle_visual_odometry",
    }
    latest = ["vehicle_status", "vehicle_land_detected"]
    gps = "vehicle_gps_position"
    if minor <= 11 and log.initial_parameters.get("EKF2_GPS_MASK", 0) > 0:
        if ("ekf_gps_position", 0) in datasets:
            gps = "ekf_gps_position"
            log.notes.append("Using blended ekf_gps_position with PDOP set to zero.")
        elif (gps, 1) in log.datasets:
            raise RuntimeError("Blending is configured but the selected ekf_gps_position was not logged.")
    if minor <= 10 and gps == "vehicle_gps_position":
        relative["gps_timestamp_rel"] = gps
    else:
        latest.append(gps)
    if minor >= 16:
        relative["airspeed_validated_timestamp_rel"] = "airspeed_validated"
    elif minor >= 13:
        latest.append("airspeed_validated")
    return relative, latest


def recorded_datasets(log):
    if ("sensor_combined", 0) not in log.datasets:
        raise RuntimeError("An EKF2 replay log must contain samples for ekf2_timestamps[0] and sensor_combined[0].")
    return {
        (name, instance): dataset
        for (name, instance), dataset in log.datasets.items()
        if name in log.preset.fields and (instance == 0 or name == "distance_sensor")
    }


def check_recorded_formats(datasets, preset):
    for (name, _), dataset in datasets.items():
        for field_name, field_type in sorted(preset.fields[name].items()):
            found = dataset.field_types.get(field_name)
            if found != field_type:
                raise RuntimeError(
                    f"ULog FORMAT mismatch for {preset.tag} at {name}.{field_name}. "
                    f"Expected {field_type}, found {found or 'missing field'}."
                )


def match_schedule_to_imu(plan, schedule, imu):
    schedule_rows = []
    for row, time_us in enumerate(schedule.timestamps):
        index = bisect.bisect_left(imu.timestamps, time_us)
        if index == len(imu.timestamps) or imu.timestamps[index] != time_us:
            continue
        frame = read_imu_frame(imu, index)
        if frame is None:
            continue
        plan.imu_frames.append(frame)
        schedule_rows.append(row)
    if len(plan.imu_frames) < 2:
        raise RuntimeError(
            "Too few EKF2 replay timestamps match valid IMU samples. "
            "Check the estimator instance and the recorded IMU topic."
        )
    skipped = len(schedule.timestamps) - len(plan.imu_frames)
    if skipped:
        plan.notes.append(f"Skipped {skipped} replay frames with no matching valid IMU sample.")
    return schedule_rows


def mark_imu_selection_changes(frames, selection):
    previous_gyro = previous_accel = 0.0
    for frame in frames:
        index = bisect.bisect_right(selection.timestamps, frame.publish_us) - 1
        if index < 0:
            continue
        gyro, accel = selection.value(index, "gyro_device_id"), selection.value(index, "accel_device_id")
        frame.reset_gyro_bias = frame.reset_gyro_bias or gyro != previous_gyro
        frame.reset_accel_bias = frame.reset_accel_bias or accel != previous_accel
        previous_gyro, previous_accel = gyro, accel


def add_recorded_aid(plan, dataset, index, frame, parameters):
    aid = read_aid(dataset, index, parameters)
    if aid is None:
        return False
    aid.publish_us = frame.publish_us
    plan.aids.append(aid)
    return True


def referenced_index(dataset, frame, offset, after_index):
    target = frame.publish_us // RELATIVE_TIMESTAMP_UNIT_US + offset
    if target < 0:
        return None
    index = bisect.bisect_left(dataset.timestamps, target * RELATIVE_TIMESTAMP_UNIT_US)
    if index == len(dataset.timestamps) or dataset.timestamps[index] // RELATIVE_TIMESTAMP_UNIT_US != target:
        return None
    if index <= after_index:
        return None
    if dataset.name == "distance_sensor" and dataset.value(index, "orientation") != ROTATION_DOWNWARD_FACING:
        return None
    return index


def add_topic_samples(plan, datasets, topic, offsets, parameters):
    referenced = sum(1 for offset in offsets if offset != RELATIVE_TIMESTAMP_INVALID)
    if not referenced:
        return
    matched = [False] * len(offsets)
    found = rejected = 0
    for dataset in datasets.values():
        if dataset.name != topic or not dataset.timestamps:
            continue
        last_index = -1
        for frame_number, (frame, offset) in enumerate(zip(plan.imu_frames, offsets)):
            if matched[frame_number] or offset == RELATIVE_TIMESTAMP_INVALID:
                continue
            index = referenced_index(dataset, frame, offset, last_index)
            if index is None:
                continue
            last_index = index
            matched[frame_number] = True
            found += 1
            if not add_recorded_aid(plan, dataset, index, frame, parameters):
                rejected += 1
    if found != referenced or rejected:
        plan.notes.append(f"{topic} · {referenced - found} missing referenced samples, {rejected} invalid samples")


def add_referenced_samples(plan, datasets, schedule, schedule_rows, parameters, relative):
    for relative_field, topic in relative.items():
        offsets = [int(schedule.value(row, relative_field)) for row in schedule_rows]
        add_topic_samples(plan, datasets, topic, offsets, parameters)


def add_latest_samples(plan, datasets, parameters, latest, schedule, schedule_rows):
    for name in latest:
        dataset = datasets.get((name, 0))
        if dataset is None or not dataset.timestamps:
            continue
        next_index = 0
        for frame, row in zip(plan.imu_frames, schedule_rows):
            first = next_index
            while next_index < len(dataset.timestamps) and dataset.timestamps[next_index] <= frame.publish_us:
                next_index += 1
            # v1.13–1.15 have no separate validated marker. Do not feed both.
            if name == "airspeed_validated" and schedule.value(row, "airspeed_timestamp_rel") != RELATIVE_TIMESTAMP_INVALID:
                continue
            if next_index != first:
                add_recorded_aid(plan, dataset, next_index - 1, frame, parameters)


def plan_from_recorded_schedule(log, parameters):
    datasets = recorded_datasets(log)
    check_recorded_formats(datasets, log.preset)
    relative, latest = scheduled_topics(log, datasets)
    schedule, imu = datasets[("ekf2_timestamps", 0)], datasets[("sensor_combined", 0)]
    plan = Plan(source_frame_count=schedule.row_count)
    schedule_rows = match_schedule_to_imu(plan, schedule, imu)
    selection = datasets.get(("sensor_selection", 0))
    if selection is not None:
        mark_imu_selection_changes(plan.imu_frames, selection)
    add_referenced_samples(plan, datasets, schedule, schedule_rows, parameters, relative)
    add_latest_samples(plan, datasets, parameters, latest, schedule, schedule_rows)
    sort_aids(plan.aids)
    return plan
