"""Validate the full LiDAR sweep and summarize matched CPU timings."""

import csv
import json
import math
import sys
from collections import defaultdict
from pathlib import Path
from statistics import median

RAYS = (90, 180, 360, 720, 1080, 1440, 2880, 5760)
MODES = ("adaptive", "10cm", "20cm", "50cm", "100cm", "200cm")


def summarize(path):
    samples = defaultdict(dict)
    for row in json.loads(path.read_text())["benchmarks"]:
        if row.get("error_occurred"):
            raise ValueError(row)
        if row["run_type"] != "iteration":
            continue
        name = row["name"]
        index = row["repetition_index"]
        ns = row["cpu_time"] * {"ns": 1, "us": 1e3, "ms": 1e6, "s": 1e9}[row["time_unit"]]
        if index in samples[name] or not math.isfinite(ns) or ns <= 0:
            raise ValueError((name, index, ns))
        samples[name][index] = ns

    with path.with_suffix(".csv").open("w", newline="") as output:
        writer = csv.writer(output)
        writer.writerow(["rays", "step_deg", "radius", "stage", "bf_us_per_scan",
                         "kd_us_per_scan", "median_speedup", "min_speedup",
                         "max_speedup", "kd_wins_out_of_10"])
        for rays in RAYS:
            for mode in MODES:
                stages = ["query", "total"]
                if mode == "adaptive":
                    stages.extend(["prepare", "cluster"])
                for stage in stages:
                    bf, kd = [], []
                    for pose in range(10):
                        for backend, times in (("bf", bf), ("kd", kd)):
                            name = f"{rays}/{pose}/{mode}/{stage}/{backend}"
                            values = samples.pop(name)
                            if len(values) < 10:
                                raise ValueError(name)
                            times.append(median(values.values()) / 1000)
                    ratios = [a / b for a, b in zip(bf, kd)]
                    stats = [median(bf), median(kd), median(ratios), min(ratios), max(ratios)]
                    writer.writerow([rays, 360 / rays, mode, stage,
                                     *(round(v, 6) for v in stats), sum(v > 1 for v in ratios)])
    if samples:
        raise ValueError("Unexpected benchmark names")


if __name__ == "__main__":
    summarize(Path(sys.argv[1]))
