"""CSV log of horizontal UAV-to-UGV distance over time (plus context columns)."""
import csv

HEADER = ["time_s", "horizontal_distance_m", "state", "uav_alt_m", "pose_age_s"]


class CsvLogger:
    def __init__(self, path):
        self._f = open(path, "w", newline="")
        self._w = csv.writer(self._f)
        self._w.writerow(HEADER)

    def log(self, t, dist, state, alt, age):
        fmt = lambda v: "" if v is None else "%.3f" % v
        self._w.writerow(["%.3f" % t, fmt(dist), state, "%.3f" % alt, fmt(age)])
        self._f.flush()

    def close(self):
        self._f.close()
