"""Plot motion, physiology, activity, emergency state and GPS from a full CSV capture."""

import argparse
import csv
import math

from serial_logger import FULL_FIELDS, validate

PANELS = (
    ("Acceleration", ("acceleration_g",), "g"),
    ("Jerk", ("jerk_gps",), "g/s"),
    ("Orientation", ("pitch_deg", "roll_deg"), "degrees"),
    ("Relative altitude", ("relative_altitude_m",), "m"),
    ("Cadence", ("cadence_spm",), "steps/min"),
    ("Steps", ("step_count",), "count"),
    ("Heart rate", ("heart_rate_bpm",), "BPM"),
    ("Movement", ("movement_state",), ""),
    ("Emergency", ("emergency_state",), ""),
)
MOVEMENT = ("Unknown", "Still", "Walking", "Running", "Stairs up", "Stairs down")
EMERGENCY = ("Normal", "Possible", "Confirmed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_path")
    parser.add_argument("--save", help="Save the plot to a file instead of opening a window")
    args = parser.parse_args()
    import matplotlib.pyplot as plt

    with open(args.csv_path, newline="", encoding="utf-8") as capture:
        reader = csv.reader(capture)
        if next(reader, None) != FULL_FIELDS:
            parser.error("a full-system CSV capture is required")
        records = [validate(FULL_FIELDS, row) for row in reader]
    if not records:
        parser.error("capture contains no data")

    timestamps = [int(row["timestamp_ms"]) for row in records]
    elapsed = [0]
    for first, second in zip(timestamps, timestamps[1:]):
        gap = (second - first) & 0xFFFFFFFF
        elapsed.append(elapsed[-1] + (gap if gap < 0x80000000 else 0))
    elapsed = [ms / 1000.0 for ms in elapsed]

    fig, axes = plt.subplots(5, 2, figsize=(13, 14), layout="constrained")
    for axis, (title, keys, units) in zip(axes.flat, PANELS):
        for key in keys:
            series = [float(row[key]) if row[key] else math.nan for row in records]
            if key == "movement_state" or key == "emergency_state":
                axis.step(elapsed, series, where="post")
                labels = MOVEMENT if key == "movement_state" else EMERGENCY
                axis.set_yticks(range(len(labels)), labels)
            else:
                axis.plot(elapsed, series, label=key)
        if len(keys) > 1:
            axis.legend()
        axis.set(title=title, xlabel="Elapsed seconds", ylabel=units)
        axis.grid(alpha=0.25)

    axis = axes.flat[-1]
    latitude = [float(r["latitude"]) if r["gps_valid"] == "1" else math.nan for r in records]
    longitude = [float(r["longitude"]) if r["gps_valid"] == "1" else math.nan for r in records]
    axis.plot(longitude, latitude, ".-")
    axis.set(title="GPS trajectory", xlabel="Longitude", ylabel="Latitude")
    axis.grid(alpha=0.25)
    if args.save:
        fig.savefig(args.save, dpi=150)
    else:
        plt.show()


if __name__ == "__main__":
    main()
