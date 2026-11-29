"""Plot a recorded wearable log or render a PNG."""
import argparse
from pathlib import Path

from serial_logger import parse_row

ACTIVITY = ("Unknown", "Still", "Walking", "Running", "Upstairs", "Downstairs")
FALL = ("Monitor", "Verify impact", "Check inactivity", "Alert")


def load_rows(path):
    with path.open(encoding="utf-8", newline="") as file:
        return [row for line in file if (row := parse_row(line)) is not None]


def draw(figure, rows):
    figure.clear()
    axes = figure.subplots(4, 2).ravel()
    t = []
    elapsed = 0
    previous = rows[0]["time_ms"]
    for row in rows:
        delta = (row["time_ms"] - previous) & 0xFFFFFFFF
        elapsed += delta if delta < 0x80000000 else 0
        t.append(elapsed / 1000.0)
        previous = row["time_ms"]

    def series(field, bit=0):
        return [row[field] if not bit or row["valid"] & bit else float("nan") for row in rows]

    for field in ("ax_g", "ay_g", "az_g"):
        axes[0].plot(t, series(field, 1), label=field)
    axes[0].set_ylabel("Acceleration (g)")
    axes[0].legend(loc="upper right")
    axes[0].twinx().plot(t, series("jerk_g_s", 1), alpha=0.35, color="black", label="Jerk")
    axes[0].set_title("Acceleration and jerk (g/s)")
    for field, bit in (("pitch_deg", 1), ("roll_deg", 1), ("yaw_deg", 2)):
        axes[1].plot(t, series(field, bit), label=field)
    axes[1].set_ylabel("Orientation (°)")
    axes[1].legend(loc="upper right")
    axes[2].plot(t, series("altitude_m", 8))
    axes[2].set_ylabel("Relative altitude (m)")
    axes[3].plot(t, series("steps"), label="Steps")
    cadence = axes[3].twinx()
    cadence.plot(t, series("cadence_spm", 4), color="tab:orange")
    cadence.set_ylabel("Cadence (steps/min)")
    axes[3].set_ylabel("Steps")
    axes[4].plot(t, series("bpm", 16), color="tab:red")
    axes[4].set_ylabel("Pulse (bpm)")
    axes[5].step(t, series("activity"), where="post")
    axes[5].set_yticks(range(len(ACTIVITY)), ACTIVITY)
    axes[6].step(t, series("fall"), where="post", color="tab:red")
    axes[6].set_yticks(range(len(FALL)), FALL)
    axes[7].plot(series("longitude", 32), series("latitude", 32), ".-")
    axes[7].set_xlabel("Longitude (°)")
    axes[7].set_ylabel("Latitude (°)")
    for axis in axes[:7]:
        axis.set_xlabel("Elapsed time (s)")
        axis.grid(alpha=0.2)


def main():
    import matplotlib.pyplot as plt

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--output", type=Path, help="Save the plot instead of opening it")
    args = parser.parse_args()
    try:
        if args.csv.stat().st_size == 0:
            parser.error(f"{args.csv} is empty. Record telemetry before plotting.")
        rows = load_rows(args.csv)
    except (OSError, UnicodeError) as error:
        parser.error(str(error))
    if not rows:
        parser.error("no valid telemetry rows")
    figure = plt.figure(figsize=(13, 10), layout="constrained")
    draw(figure, rows)
    if args.output:
        figure.savefig(args.output, dpi=160)
    else:
        plt.show()


if __name__ == "__main__":
    main()
