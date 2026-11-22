"""Validate and capture the F103 USART1 stream in either firmware mode."""

import argparse
import csv
import math
import time

PROBE_FIELDS = (
    "timestamp_ms,mpu_id,mpu_status,bmp_id,bmp_status,max_id,max_status,"
    "oled_status,gps_sentences,i2c_init,spi_init,uart_status,clock_status"
).split(",")
FULL_FIELDS = (
    "timestamp_ms,step_count,cadence_spm,pitch_deg,roll_deg,acceleration_g,jerk_gps,"
    "relative_altitude_m,heart_rate_bpm,heart_rate_valid,latitude,longitude,gps_valid,"
    "movement_state,direction,emergency_state,sensor_status"
).split(",")
SCHEMAS = {"probe": PROBE_FIELDS, "full": FULL_FIELDS}


def validate(fields, row):
    """Raise ValueError for malformed, out-of-range or inconsistent fields."""
    if len(fields) != len(row):
        raise ValueError("field count")
    values = dict(zip(fields, row))
    unsigned = {"timestamp_ms", "step_count", "gps_sentences", "sensor_status"}
    limits = {
        "mpu_id": 255, "bmp_id": 255, "max_id": 255, "clock_status": 2,
        "movement_state": 5, "direction": 2, "emergency_state": 2,
        "heart_rate_valid": 1, "gps_valid": 1, "i2c_init": 9, "spi_init": 9,
    }
    for name, value in values.items():
        if name in unsigned or name in limits or name.endswith("_status"):
            if not value.isascii() or not value.isdecimal():
                raise ValueError(name)
            if int(value) > limits.get(name, 9 if name.endswith("_status") and name not in unsigned else 0xFFFFFFFF):
                raise ValueError(name)
        elif value and not math.isfinite(float(value)):
            raise ValueError(name)
    if fields == FULL_FIELDS:
        for flag, keys in (("gps_valid", ("latitude", "longitude")), ("heart_rate_valid", ("heart_rate_bpm",))):
            if any(bool(values[key]) != (values[flag] == "1") for key in keys):
                raise ValueError(flag)
        if values["gps_valid"] == "1":
            if abs(float(values["latitude"])) > 90 or abs(float(values["longitude"])) > 180:
                raise ValueError("coordinates")
    return values


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="Serial port, for example COM5 or /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--mode", choices=("auto", *SCHEMAS), default="auto")
    parser.add_argument("--output", default="wearable.csv")
    args = parser.parse_args()
    import serial

    fields = SCHEMAS.get(args.mode)
    writer = None
    last_report = 0.0
    rejected = 0
    buffer = bytearray()
    overflow = False
    try:
        with serial.Serial(args.port, args.baud, timeout=1) as port, open(
            args.output, "x", newline="", encoding="utf-8"
        ) as output:
            while True:
                chunk = port.read_until(b"\n", size=256)
                if not chunk:
                    continue
                buffer.extend(chunk)
                overflow |= len(buffer) > 256
                if overflow:
                    buffer.clear()
                if not chunk.endswith(b"\n"):
                    continue
                if overflow:
                    rejected += 1
                    overflow = False
                    continue
                raw = bytes(buffer)
                buffer.clear()
                try:
                    row = raw.decode("ascii").strip().split(",")
                    header = next((schema for schema in SCHEMAS.values() if row == schema), None)
                    if header:
                        if fields is not None and fields != header:
                            parser.error("firmware mode changed or mismatches --mode")
                        fields = header
                        continue
                    candidate = fields or next((schema for schema in SCHEMAS.values() if len(schema) == len(row)), None)
                    if candidate is None:
                        raise ValueError("unknown record")
                    values = validate(candidate, row)
                except (UnicodeError, ValueError):
                    rejected += 1
                    continue
                fields = candidate
                if writer is None:
                    writer = csv.writer(output)
                    writer.writerow(fields)
                writer.writerow(row)
                output.flush()
                now = time.monotonic()
                if now - last_report >= 1.0:
                    keys = ("timestamp_ms", "mpu_id", "mpu_status", "bmp_id", "bmp_status") if fields == PROBE_FIELDS else (
                        "timestamp_ms", "step_count", "heart_rate_bpm", "movement_state", "emergency_state"
                    )
                    print(" ".join(f"{key}={values[key] or '-'}" for key in keys), f"rejected={rejected}", flush=True)
                    last_report = now
    except KeyboardInterrupt:
        print(f"\nCapture finished. Rejected rows: {rejected}")


if __name__ == "__main__":
    main()
