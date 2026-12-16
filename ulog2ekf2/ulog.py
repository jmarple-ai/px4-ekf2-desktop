import enum

import numpy as np
from pyulog import ULog
from pyulog.core import ULogException

from px4_versions import TOPICS, select_preset, translated_parameters

SDLOG_PROFILE_ESTIMATOR_REPLAY = 2
LOADED_TOPICS = sorted(TOPICS | {"vehicle_imu", "aux_global_position"})


class InputMode(enum.Enum):
    SELECTED_SENSORS = enum.auto()
    RECORDED_SCHEDULE = enum.auto()
    MULTIPLE_SCHEDULES = enum.auto()


class Dataset:
    def __init__(self, data, field_types, preset):
        self.name = data.name
        self.field_types = field_types
        self.preset = preset
        fields = preset.fields.get(self.name, {})
        self.sample_time_field = "timestamp_sample" if "timestamp_sample" in fields else "timestamp"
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
    def __init__(self, path, release=""):
        try:
            ulog = ULog(path, LOADED_TOPICS)
        except OSError as e:
            raise RuntimeError(f"Cannot read ULog: {path}") from e
        except ULogException as e:
            raise RuntimeError(f"Invalid ULog: {e}") from e
        self.initial_parameters = ulog.initial_parameters
        self.release_word = ulog.msg_info_dict.get("ver_sw_release", 0)
        self.git_commit = str(ulog.msg_info_dict.get("ver_sw", ""))
        self.notes = []
        self.input_mode = self._input_mode(ulog.data_list)
        self.preset = select_preset(
            self.release_word, self.git_commit, release, self.input_mode == InputMode.SELECTED_SENSORS, self.notes
        )
        self.initial_parameters = translated_parameters(self.initial_parameters, self.preset.minor, self.notes)
        datasets = {}
        for data in ulog.data_list:
            field_types = {
                name: f"{kind}[{size}]" if size > 0 else kind
                for kind, size, name in ulog.message_formats[data.name].fields
            }
            datasets[(data.name, data.multi_id)] = Dataset(data, field_types, self.preset)
        self.datasets = dict(sorted(datasets.items()))
        if ulog.dropouts:
            self.notes.append(f"The ULog contains {len(ulog.dropouts)} logging dropouts.")
        if ulog.file_corruption:
            self.notes.append("The ULog reader detected data corruption.")
        if any(name.startswith("EKF2_") for _, name, _ in ulog.changed_parameters):
            self.notes.append("EKF2 parameters changed during logging. The input file holds their initial values.")

    def _input_mode(self, data_list):
        profile = int(self.initial_parameters.get("SDLOG_PROFILE", 0))
        active = {d.multi_id for d in data_list if d.name == "ekf2_timestamps" and np.any(d.data["timestamp"])}
        if not (profile & SDLOG_PROFILE_ESTIMATOR_REPLAY) or 0 not in active:
            return InputMode.SELECTED_SENSORS
        if len(active) > 1:
            return InputMode.MULTIPLE_SCHEDULES
        return InputMode.RECORDED_SCHEDULE

    def has_recorded_schedule(self):
        return self.input_mode == InputMode.RECORDED_SCHEDULE
