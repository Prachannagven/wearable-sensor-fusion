# Host tests

Use a C11 compiler with CMake and CTest. From the repository root:

```text
cmake -S project/tests -B project/build/host
cmake --build project/build/host
ctest --test-dir project/build/host -C Debug --output-on-failure
```

The fixtures exercise rolling-buffer wrap, filters, cadence and timer rollover, pressure compensation, GPS checksum and timeout, PPG beat intervals, stale acquisition, CSV, and both state machines. The inputs are synthetic or drawn from datasheet examples. Hardware test procedures are in [TESTING.md](../docs/TESTING.md).
