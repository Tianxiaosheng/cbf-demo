#!/usr/bin/env python3

import csv
import sys

import matplotlib.pyplot as plt


def load_trace(path):
    with open(path, newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        rows = list(reader)

    data = {key: [] for key in rows[0].keys()}
    for row in rows:
        for key, value in row.items():
            data[key].append(float(value))
    return data


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "cbf_trace.csv"
    data = load_trace(path)

    figure, axes = plt.subplots(3, 1, figsize=(10, 10), sharex=True)

    axes[0].plot(data["time"], data["dist_no_cbf"], label="distance without CBF", linewidth=2)
    axes[0].plot(data["time"], data["dist_with_cbf"], label="distance with CBF", linewidth=2)
    axes[0].set_ylabel("gap (m)")
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(data["time"], data["v_no_cbf"], label="speed without CBF", linewidth=2)
    axes[1].plot(data["time"], data["v_with_cbf"], label="speed with CBF", linewidth=2)
    axes[1].set_ylabel("speed (m/s)")
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)

    axes[2].plot(data["time"], data["a_no_cbf"], label="acceleration without CBF", linewidth=2)
    axes[2].plot(data["time"], data["a_with_cbf"], label="acceleration with CBF", linewidth=2)
    axes[2].set_ylabel("accel (m/s^2)")
    axes[2].set_xlabel("time (s)")
    axes[2].legend()
    axes[2].grid(True, alpha=0.3)

    figure.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()