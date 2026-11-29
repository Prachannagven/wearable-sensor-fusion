"""Validate and record full-system wearable CSV telemetry."""
import argparse
import csv
import math
import sys
from pathlib import Path

BASE_FIELDS = (
    "time_ms activity direction fall steps cadence_spm ax_g ay_g az_g jerk_g_s "
    "pitch_deg roll_deg yaw_deg altitude_m bpm latitude longitude valid errors "
    "possible_falls confirmed_falls rejected_falls missed ppg_lost uart_lost tx_dropped"
).split()
SENSOR_FIELDS = "imu_health mag_health baro_health ppg_health gps_health oled_health".split()
HEALTH_FIELDS = BASE_FIELDS + SENSOR_FIELDS
FIELDS = HEALTH_FIELDS + ["satellites_in_view"]
FLOAT_FIELDS = {
    "cadence_spm", "ax_g", "ay_g", "az_g", "jerk_g_s", "pitch_deg", "roll_deg",
    "yaw_deg", "altitude_m", "latitude", "longitude",
}


def parse_row(line):
    """Return typed CSV fields, or None for a header, diagnostic or invalid row."""
    if isinstance(line, bytes):
        try:
            line = line.decode("ascii")
        except UnicodeDecodeError:
            return None
    if not line.endswith("\n"):
        return None
    try:
        values = next(csv.reader([line], strict=True))
        if len(values) not in (len(BASE_FIELDS), len(HEALTH_FIELDS), len(FIELDS)):
            return None
        row = {}
        for key, value in zip(FIELDS, values):
            if (key in SENSOR_FIELDS or key == "satellites_in_view") and not value:
                continue
            number = float(value) if key in FLOAT_FIELDS else int(value)
            if key in FLOAT_FIELDS:
                if not math.isfinite(number):
                    return None
            elif not 0 <= number <= 0xFFFFFFFF:
                return None
            if key in SENSOR_FIELDS and number > 3:
                return None
            if key == "satellites_in_view" and number > 255:
                return None
            row[key] = number
        if (row["activity"] > 5 or row["direction"] > 2 or row["fall"] > 3
                or row["valid"] > 127 or row["errors"] > 511
                or abs(row["latitude"]) > 90 or abs(row["longitude"]) > 180):
            return None
        return row
    except (csv.Error, StopIteration, ValueError):
        return None


def log(port, baud, output):
    import serial

    alerts = False
    invalid = 0
    with serial.Serial(port, baud, timeout=0.25) as uart, output.open(
            "x", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, FIELDS)
        writer.writeheader()
        try:
            while True:
                line = uart.read_until(size=512)
                if not line:
                    continue
                row = parse_row(line)
                if row is None:
                    if not line.startswith(b"time_ms,"):
                        invalid += 1
                    continue
                writer.writerow(row)
                file.flush()
                active = row["fall"] == 3
                if active and not alerts:
                    print(f"FALL ALERT at {row['time_ms']} ms", file=sys.stderr)
                alerts = active
        except KeyboardInterrupt:
            print(f"Stopped recording. Ignored {invalid} invalid rows.", file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="Serial port, for example COM8 or /dev/ttyUSB0")
    parser.add_argument("output", type=Path, help="New CSV file")
    parser.add_argument("--baud", type=int, default=115200)
    args = parser.parse_args()
    try:
        log(args.port, args.baud, args.output)
    except (ImportError, OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
