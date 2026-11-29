"""Compile and run the deterministic C tests with a native GCC or Clang."""
import argparse
import os
from pathlib import Path
import subprocess

PROJECT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default=os.environ.get("CC", "gcc"))
    parser.add_argument("--output", type=Path, default=PROJECT.parent / "build" / "host-tests")
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    cc = [args.cc, "-std=c11", "-O2", "-g", "-Wall", "-Wextra", "-Werror",
          "-I", str(PROJECT / "Inc")]
    core = sorted((PROJECT / "Src" / "signal-processing").glob("*.c"))
    core += sorted((PROJECT / "Src" / "classification").glob("*.c"))
    core += [PROJECT / "Src" / "app" / (name + ".c") for name in ("scheduler", "state_manager")]
    objects = {}
    for source in core:
        obj = output / (source.stem + ".o")
        subprocess.run(cc + ["-c", str(source), "-o", str(obj)], check=True)
        objects[source.stem] = str(obj)

    cmsis = PROJECT.parent / "cube-mx" / "project-pinmapping" / "Drivers" / "CMSIS"
    cmsis_flags = ["-isystem", str(cmsis / "Include"),
                   "-isystem", str(cmsis / "Device" / "ST" / "STM32F4xx" / "Include")]
    driver_tests = {"test_telemetry": "app/telemetry.c", "test_neo6m": "sensor-drivers/neo6m.c"}
    tests = sorted(Path(__file__).resolve().parent.rglob("test_*.c"))
    suffix = ".exe" if os.name == "nt" else ""

    for test in tests:
        executable = output / (test.stem + suffix)
        command = cc + [str(test), *objects.values()]
        if source := driver_tests.get(test.stem):
            command += [*cmsis_flags, str(PROJECT / "Src" / source)]
        subprocess.run(command + ["-lm", "-o", str(executable)], check=True)
        subprocess.run([str(executable)], check=True, cwd=output)
        print(f"PASS {test.stem}", flush=True)

    direction = output / ("test_direction_estimation_calibrated" + suffix)
    subprocess.run(cc + ["-DAPP_DIRECTION_POLARITY=1",
                        str(PROJECT / "tests/classification/test_direction_estimation.c"),
                        str(PROJECT / "Src/classification/direction_estimation.c"),
                        "-lm", "-o", str(direction)], check=True)
    subprocess.run([str(direction)], check=True, cwd=output)
    print("PASS test_direction_estimation_calibrated")
    print(f"{len(tests) + 1} checks passed")


if __name__ == "__main__":
    main()
