"""Render the acceleration and mountain-route charts from the simulator CSV."""

import argparse
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

MODES = {"normal": ("#364a56", "Normal"),
         "eco": ("#067065", "Eco"),
         "sport": ("#b54320", "Sport")}
ACCEL = {"flat-0-100": "Ровная дорога · 0–100",
         "uphill-0-100": "Подъём +6% · 0–100",
         "downhill-0-100": "Спуск −6% · 0–100",
         "uphill-60-100": "Обгон на подъёме +3% · 60–100"}


def values(rows, key, scale=1):
    return [float(row[key]) * scale for row in rows]


def style(ax):
    ax.grid(alpha=0.23)
    ax.spines[["top", "right"]].set_visible(False)


def time_to_100(times, speed):
    for t0, t1, v0, v1 in zip(times, times[1:], speed, speed[1:]):
        if v0 < 100 <= v1:
            return t0 + (t1 - t0) * (100 - v0) / (v1 - v0)
    return None


def acceleration(data, output):
    fig, axes = plt.subplots(2, 2, figsize=(10, 6), dpi=140, layout="constrained")
    fig.suptitle("Santa Fe CM · расчётные разгоны", fontsize=15, fontweight="bold")
    for ax, (scenario, title) in zip(axes.flat, ACCEL.items()):
        for mode, (color, label) in MODES.items():
            rows = data[scenario, mode]
            times = values(rows, "time_ms", 0.001)
            speed = values(rows, "speed_kmh")
            hit = time_to_100(times, speed)
            estimate = "до 100 не дошла" if hit is None else f"{hit:.1f} с"
            ax.plot(times, speed, color=color, linewidth=1.7, label=f"{label} · {estimate}")
        ax.axhline(100, color="#54636b", linewidth=0.6, linestyle="--")
        ax.set(title=title, xlabel="Время, с", ylabel="Скорость, км/ч")
        ax.legend(loc="lower right", frameon=False, fontsize=8)
        style(ax)
    fig.savefig(output / "drive.png", facecolor="white")
    plt.close(fig)


def mountain(data, output):
    fig, axes = plt.subplots(4, 1, figsize=(10, 7.6), dpi=140, sharex=True, layout="constrained")
    fig.suptitle("Santa Fe CM · горный маршрут 1,4 км", fontsize=15, fontweight="bold")
    axes[0].set_ylabel("Высота, м")
    axes[1].set_ylabel("Скорость, км/ч")
    axes[2].set_ylabel("Передача")
    axes[2].set_yticks(range(1, 6))
    axes[3].set_ylabel("Тормоз, %")
    axes[3].set_xlabel("Дистанция, м")
    for mode, (color, label) in MODES.items():
        rows = data["mountain-route", mode]
        distance = values(rows, "distance_m")
        if mode == "normal":
            elevation = values(rows, "elevation_m")
            axes[0].plot(distance, elevation, color="#4d5960", linewidth=1.6)
            axes[0].fill_between(distance, elevation, color="#dbe4e6")
            axes[1].plot(distance, values(rows, "driver_target_kmh"),
                         color="#657578", linestyle="--", linewidth=1, label="Цель водителя")
        axes[1].plot(distance, values(rows, "speed_kmh"), color=color, label=label)
        axes[2].step(distance, values(rows, "gear"), where="post", color=color, label=label)
        axes[3].plot(distance, values(rows, "brake_percent"), color=color)
    axes[1].legend(loc="lower center", ncol=4, frameon=False, fontsize=8)
    for ax in axes:
        style(ax)
    fig.savefig(output / "mountain.png", facecolor="white")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_path", type=Path)
    parser.add_argument("output_directory", type=Path)
    args = parser.parse_args()
    traces = defaultdict(list)
    with args.csv_path.open(newline="") as source:
        for row in csv.DictReader(source):
            traces[row["scenario"], row["mode"]].append(row)
    if any(not traces[scenario, mode] for scenario in (*ACCEL, "mountain-route") for mode in MODES):
        parser.error("CSV must contain all drive scenarios and modes")
    args.output_directory.mkdir(parents=True, exist_ok=True)
    acceleration(traces, args.output_directory)
    mountain(traces, args.output_directory)


if __name__ == "__main__":
    main()
