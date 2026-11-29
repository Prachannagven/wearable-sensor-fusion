"""View validated wearable telemetry and alerts live on a serial port."""
import argparse
from collections import deque
import csv
from pathlib import Path

from plot_sensor_data import draw
from serial_logger import FIELDS, parse_row


def main():
    import matplotlib.pyplot as plt
    import serial

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--samples", type=int, default=300, help="Rows retained in the live plot")
    parser.add_argument("--log", type=Path, help="Write a new CSV file while viewing")
    args = parser.parse_args()
    if args.samples < 1:
        parser.error("--samples must be positive")

    rows = deque(maxlen=args.samples)
    pending = bytearray()
    figure = plt.figure(figsize=(13, 10), layout="constrained")
    with serial.Serial(args.port, args.baud, timeout=0) as uart:
        logfile = args.log.open("x", newline="", encoding="utf-8") if args.log else None
        writer = csv.DictWriter(logfile, FIELDS) if logfile else None
        try:
            if writer:
                writer.writeheader()

            def update():
                pending.extend(uart.read(4096))
                changed = False
                while (end := pending.find(b"\n")) >= 0:
                    row = parse_row(bytes(pending[:end + 1]))
                    del pending[:end + 1]
                    if row is None:
                        continue
                    rows.append(row)
                    changed = True
                    if writer:
                        writer.writerow(row)
                        logfile.flush()
                if len(pending) > 512:
                    pending.clear()
                if changed:
                    draw(figure, list(rows))
                    active = rows[-1]["fall"] == 3
                    figure.suptitle("FALL ALERT" if active else "Wearable telemetry",
                                    color="red" if active else "black")
                    figure.canvas.draw_idle()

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
