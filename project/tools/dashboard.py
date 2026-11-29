"""View validated wearable telemetry and alerts live on a serial port."""
import argparse
from collections import deque
import csv
from pathlib import Path
from time import monotonic

from plot_sensor_data import draw
from serial_logger import FIELDS, SENSOR_FIELDS, parse_row

UNKNOWN, WAITING, READY, FAULT = range(4)
SENSOR_LABELS = ("IMU", "Magnetometer", "Barometer", "Pulse sensor", "GPS", "OLED")
WAIT_LABELS = ("Waiting for valid motion", "Waiting for field", "Waiting for pressure",
               "No pulse yet", "Waiting for fix", "Waiting for refresh")
STATUS_COLORS = ("#9ca3af", "#d4a000", "#16844f", "#bf352f")
TELEMETRY_TIMEOUT_S = 2.0


def sensor_statuses(row):
    """Return current health codes, with a conservative fallback for older firmware."""
    if row is None:
        return (UNKNOWN,) * len(SENSOR_FIELDS)
    valid, errors = row["valid"], row["errors"]

    def legacy(reading_bit, fault_bit):
        return FAULT if errors & fault_bit else READY if valid & reading_bit else WAITING

    fallback = (legacy(1, 1), READY if valid & 2 else UNKNOWN, legacy(8, 2),
                legacy(16, 4), legacy(32, 8), UNKNOWN)
    return tuple(row.get(field, old) for field, old in zip(SENSOR_FIELDS, fallback))


def draw_sensor_lights(panel, row):
    panel.clear()
    ax = panel.subplots()
    ax.set_axis_off()
    statuses = sensor_statuses(row)
    positions = range(len(statuses))
    ax.scatter(positions, [0.68] * len(statuses), c=[STATUS_COLORS[s] for s in statuses], s=105)
    for i, (label, status) in enumerate(zip(SENSOR_LABELS, statuses)):
        detail = ("Unknown", WAIT_LABELS[i], "Reading" if i < 5 else "Online", "Fault")[status]
        ax.text(i, 0.38, label, ha="center", va="center", weight="bold")
        if label == "GPS" and row is not None:
            count = row.get("satellites_in_view", "—")
            mark = "✓ Fix" if row["valid"] & 32 else "× No fix"
            ax.text(i, 0.11, f"{count} in view\n{mark}", ha="center", va="center", fontsize="x-small")
            continue
        ax.text(i, 0.12, detail, ha="center", va="center", fontsize="small")
    ax.set(xlim=(-0.6, len(statuses) - 0.4), ylim=(0, 1))


def main():
    import matplotlib.pyplot as plt
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="Serial port, for example COM8 or /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--samples", type=int, default=300, help="Rows retained in the live plot")
    parser.add_argument("--log", type=Path, help="Write a new CSV file while viewing")
    args = parser.parse_args()
    if args.samples < 1:
        parser.error("--samples must be positive")

    rows = deque(maxlen=args.samples)
    pending = bytearray()
    figure = plt.figure(figsize=(13, 10), layout="constrained")
    status_panel, charts = figure.subfigures(2, 1, height_ratios=(1, 9))
    draw_sensor_lights(status_panel, None)
    figure.suptitle("Waiting for telemetry")
    last_row_at = None
    showing_live = False
    connected = True
    try:
        stream = serial.Serial(args.port, args.baud, timeout=0)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")
    with stream:
        logfile = args.log.open("x", newline="", encoding="utf-8") if args.log else None
        writer = csv.DictWriter(logfile, FIELDS) if logfile else None
        try:
            if writer:
                writer.writeheader()

            def update():
                nonlocal last_row_at, showing_live, connected
                if connected:
                    try:
                        pending.extend(stream.read(4096))
                    except OSError:
                        connected = False
                        pending.clear()
                changed = False
                while (end := pending.find(b"\n")) >= 0:
                    row = parse_row(bytes(pending[:end + 1]))
                    del pending[:end + 1]
                    if row is None:
                        continue
                    rows.append(row)
                    last_row_at = monotonic()
                    changed = True
                    if writer:
                        writer.writerow(row)
                        logfile.flush()
                if len(pending) > 512:
                    pending.clear()
                live = connected and last_row_at is not None and monotonic() - last_row_at < TELEMETRY_TIMEOUT_S
                if changed:
                    draw(charts, list(rows))
                if changed or live != showing_live or not connected:
                    showing_live = live
                    draw_sensor_lights(status_panel, rows[-1] if live else None)
                    active = bool(rows) and rows[-1]["fall"] == 3
                    if live:
                        title = "FALL ALERT" if active else "Wearable telemetry"
                    else:
                        title = "Serial disconnected" if not connected else "No recent telemetry"
                        if active:
                            title += " · last received: FALL ALERT"
                    figure.suptitle(title, color="red" if active else "black")
                    figure.canvas.draw_idle()
                if not connected:
                    timer.stop()

            timer = figure.canvas.new_timer(interval=500)
            timer.add_callback(update)
            timer.start()
            plt.show()
            timer.stop()
        finally:
            if logfile:
                logfile.close()


if __name__ == "__main__":
    main()
