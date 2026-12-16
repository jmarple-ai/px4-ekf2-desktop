import argparse
import os
import sys

from recorded_schedule import plan_from_recorded_schedule
from samples import ConversionParameters
from selected_sensors import plan_from_selected_sensors, sensor_catalog
from ulog import Log
from write_ekf2_input import write_input_file


def sensor_choice(text):
    group, separator, topic = text.partition("=")
    if not separator or not group:
        raise argparse.ArgumentTypeError("use GROUP=TOPIC[INSTANCE]")
    return group, "" if topic == "none" else topic


def parse_arguments():
    parser = argparse.ArgumentParser(
        prog="ulog2ekf2.py", description="Convert a PX4 v1.9.0-v1.17.0 ULog into an EKF2 input file."
    )
    parser.add_argument("log", metavar="LOG.ulg")
    parser.add_argument("--output", metavar="FILE.ekf2", help="default: the log path with the extension .ekf2")
    parser.add_argument("--release", default="", metavar="TAG", help="read a build based on this release")
    parser.add_argument(
        "--sensor", action="append", default=[], type=sensor_choice, metavar="GROUP=TOPIC[INSTANCE]",
        help="choose a sensor; repeatable; TOPIC none omits an aiding sensor",
    )
    parser.add_argument("--list-sensors", action="store_true", help="list the sensors in the log and exit")
    arguments = parser.parse_args()
    if arguments.output is None:
        arguments.output = os.path.splitext(arguments.log)[0] + ".ekf2"
    return arguments


def print_sensors(log):
    catalog = sensor_catalog(log)
    if not catalog:
        print("This log replays its recorded EKF2 schedule. Sensor selection does not apply.")
        return
    for group in catalog:
        print(f"{group.key} ({group.label}): {group.selected or 'none'}")
        for option in group.options:
            rate = f"{option.rate_hz:.1f} Hz" if option.rate_hz is not None else "-"
            line = f"  {option.topic_id}  {rate}"
            if option.device:
                line += f"  {option.device}"
            if option.unavailable:
                line += f"  unavailable: {option.unavailable}"
            print(line)


def convert(arguments):
    log = Log(arguments.log, arguments.release)
    release = log.preset.tag
    if arguments.list_sensors:
        for note in log.notes:
            print(note, file=sys.stderr)
        print_sensors(log)
        return
    sensors = dict(arguments.sensor)
    if os.path.exists(arguments.output) and os.path.samefile(arguments.log, arguments.output):
        raise RuntimeError("The output must have a different path from the log.")
    if log.has_recorded_schedule() and sensors:
        raise RuntimeError("This log uses its recorded EKF2 replay schedule. --sensor does not apply.")
    if ("aux_global_position", 0) in log.datasets and log.initial_parameters.get("EKF2_AGP_CTRL", 0) != 0:
        print("This log uses the auxiliary global position module, which ekf2-replay cannot process.", file=sys.stderr)
    parameters = ConversionParameters.from_log(log.initial_parameters, log.preset.minor)
    if log.has_recorded_schedule():
        plan = plan_from_recorded_schedule(log, parameters)
    else:
        plan = plan_from_selected_sensors(log, sensors, parameters)
    for note in log.notes + plan.notes:
        print(note, file=sys.stderr)
    aiding_lines = write_input_file(arguments.output, plan, log.initial_parameters)
    print(
        f"{release} | {len(plan.imu_frames)}/{plan.source_frame_count} IMU frames"
        f" | {aiding_lines} aiding inputs | {arguments.output}"
    )


def main():
    arguments = parse_arguments()
    try:
        convert(arguments)
    except (RuntimeError, OSError) as e:
        print(f"ulog2ekf2: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
