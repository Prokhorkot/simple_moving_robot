"""Plot matched per-pose median CPU times from Google Benchmark JSON."""

import json
import sys
from collections import defaultdict
from pathlib import Path
from statistics import median

import matplotlib.pyplot as plt


def load(path):
    samples = defaultdict(list)
    for row in json.loads(path.read_text())["benchmarks"]:
        if row["run_type"] != "iteration":
            continue
        rays, pose, radius, stage, backend = row["name"].split("/")[:5]
        ns = row["cpu_time"] * {"ns": 1, "us": 1e3, "ms": 1e6, "s": 1e9}[row["time_unit"]]
        samples[radius, stage, int(rays), pose, int(row["points"]), backend].append(ns)
    return {key: median(values) for key, values in samples.items()}


def plot(times, radius, output):
    fig, axes = plt.subplots(2, 3, figsize=(13, 7), layout="constrained")
    fig.suptitle(f"LiDAR neighbour search · {radius} · median CPU time per pose")
    stages = {
        "prepare": ("Preparation", "µs"),
        "query": ("Mean query", "ns"),
        "total": ("Search including preparation", "µs"),
        "cluster": ("Clustering", "µs"),
    }
    for ax, (stage, (title, unit)) in zip(axes.flat, stages.items()):
        for backend, label in [("bf", "Brute force"), ("kd", "KD-tree")]:
            data = [(rays if stage == "cluster" else n, ns / (n if stage == "query" else 1000))
                    for (mode, task, rays, _, n, alg), ns in times.items()
                    if mode == radius and task == stage and alg == backend]
            if data:
                x, y = zip(*data)
                ax.scatter(x, y, label=label, alpha=0.65, s=15)
        if not ax.has_data():
            ax.set_visible(False)
            continue
        ax.set(title=title, xlabel="Rays" if stage == "cluster" else "Valid points",
               ylabel=unit, yscale="log")
        ax.legend()
    ax = axes[1, 1]
    for (mode, stage, rays, pose, n, alg), ns in times.items():
        if mode == radius and stage == "total" and alg == "bf":
            kd = times[mode, stage, rays, pose, n, "kd"]
            ax.scatter(360 / rays, ns / kd, color="teal", alpha=0.6, s=15)
    ax.axhline(1, color="gray", linestyle="--")
    ax.set(title="Total search speedup", xlabel="Angular step (degrees)",
           ylabel="Brute force / KD-tree", xscale="log")
    axes[1, 2].set_visible(False)
    fig.savefig(output, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    path = Path(sys.argv[1])
    times = load(path)
    if not times:
        sys.exit("Expected raw benchmark repetitions")
    for mode in sorted({key[0] for key in times}):
        plot(times, mode, path.with_name(f"{path.stem}-{mode}.png"))
