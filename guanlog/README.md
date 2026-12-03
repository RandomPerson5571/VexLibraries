# guanlog

Header-only C++17 telemetry for PROS V5, with a Python bridge to Foxglove.
No custom dashboard or desktop application. No LemLib dependency.

## Install in a PROS project

Build the template from this checkout:

```sh
make template
```

Then, in your robot project (replace `/path/to/guanlog` with the checkout path):

```sh
pros conduct fetch /path/to/guanlog/dist/guanlog@0.1.0.zip
pros conduct apply guanlog@0.1.0
pros make
```

The template installs `include/guanlog/*.hpp` and the bridge, example and docs
under `share/guanlog/`. It supports PROS kernel 4.2.1 and newer 4.x releases.
The library is header-only, like guanid: no `.a` or separate library compilation
is needed. Importing it does not start tasks or modify robot code.

## Robot setup

See [examples/pros_example.cpp](examples/pros_example.cpp). Keep one global
`guanlog::Telemetry<>`, call `startTelemetry()` once from `initialize()`, then:

```cpp
telemetry.publish("drive.left.rpm", leftRPM);
telemetry.publish("drive.right.rpm", rightRPM);
telemetry.publish("pose.x_in", pose.x);
telemetry.publish("controller.error", error, false); // SD only
```

Your existing sensor/control tasks choose the sampling rate (e.g. 100 Hz).
`publish` copies a finite scalar into bounded storage; it never performs I/O or
waits for a mutex. It returns false for contention, invalid names/values or a
full channel registry. Names are 1–47 ASCII letters, digits, dots, underscores
or hyphens. Include units in names; the library does no unit conversion.

Call `service(100)` every ~10 ms from exactly one background task. It drains
queued samples to SD and streams the latest changed value for each live channel
every 100 ms. `service(0)` disables serial streaming. The worker can block on
serial or SD; producers continue and drop data when buffers fill. Default limits
are 32 channels and 512 samples; override template parameters as needed. Overflow
removes the oldest queued sample. `queueDrops()` reports overflow (`UINT32_MAX`
means its lock could not be obtained); `busyDrops()` reports producer contention.
Sequence gaps in the live feed are expected because it is downsampled.

Open an SD log with `openLog("/usd/run-001.gt1")` before starting the worker or
from the worker itself. Opening appends, never truncates. Use a new filename per
boot/run; a missing card returns false and live streaming continues. Check
`ioError()` from the service task for write/flush errors. Files flush every second;
power loss can lose recent data. For clean shutdown, stop producers, finish a
service call to drain the queue, then call `closeLog()` from the worker. Never
destroy the object while any task references it. No tasks are owned or killed by
the library. SD logging is best-effort, not a guarantee of lossless 100 Hz capture.

## Wireless controller → Mac → Foxglove

1. Pair the V5 Controller and Brain, run the instrumented program and connect
   the controller to the Mac with a USB data cable.
2. Verify `pros terminal v5 --no-banner` displays `GT1,...` lines. Use automatic
   V5 selection: PROS CLI 3.5.6 chooses its controller-specific wireless transport
   this way. Passing a device pathname bypasses that detection in this version.
3. Install the bridge dependencies in a Python 3.10+ virtual environment:

```sh
python3 -m venv .venv
.venv/bin/pip install -r tools/requirements.txt
pros terminal v5 --no-banner | .venv/bin/python tools/bridge.py --mcap live.mcap
```

Run that pipeline in an interactive terminal so PROS can read terminal input.
Do **not** pass `--raw`: PROS must decode the V5 framing. This bridge consumes
already-decoded terminal output, not a raw pyserial stream. Keep other console
messages on separate lines. Diagnostics go to stderr; malformed lines are ignored.

In Foxglove choose **Open connection → Foxglove WebSocket**, then
`ws://localhost:8765`. Add a Plot panel and select, for example,
`/guanlog/drive.left.rpm.value` and `/guanlog/drive.right.rpm.value`.
The server binds only to loopback. Restart the bridge after a robot reboot;
recordings from separate boots should be separate input files.

Start with a few channels at 10 Hz and measure radio throughput and drop counts.
Controller transport and achieved rates still require a real-hardware test.
Direct Brain USB uses the same firmware and bridge for a baseline test. No
controller program, second Brain, VEXLink receiver or robot-side WebSocket is used.

## Replay SD recordings

Copy a `.gt1` file from the robot SD card and convert it:

```sh
.venv/bin/python tools/bridge.py --input run-001.gt1 --no-server --mcap run-001.mcap
```

Open the resulting MCAP in Foxglove. Conversion uses robot timestamps (including
32-bit timer rollover), preserving timing rather than conversion speed. Wall time
is anchored to conversion start because the robot supplies uptime, not a UTC
clock. Numeric topics expose `value`, `robot_time_ms`, and `sequence`. Pose is
available as numeric plots; a 3D scene/field display is not included.

Wire/SD format: `GT1,<uint32 milliseconds>,<uint32 sequence>,<name>,<finite double>\n`.
There is no checksum or delivery acknowledgment; monitor drops and use SD for
higher-rate analysis. MCAP output refuses to overwrite an existing file.

## Development

`make test` runs C++ buffer tests with ASan/UBSan and Python parser/time tests.
`make template` creates a reproducible ZIP and SHA256 checksum in `dist/`.
`python scripts/test_template.py /tmp/new-consumer dist/guanlog@0.1.0.zip`
installs with real Conductor and builds a disposable consumer via `pros make`.
Requires PROS CLI and its ARM toolchain on PATH; no upload is performed.

References: [PROS wireless support](https://pros.cs.purdue.edu/v5/tutorials/topical/wireless-upload.html),
[PROS controller terminal implementation](https://github.com/purduesigbots/pros-cli/blob/3.5.6/pros/cli/terminal.py),
[Foxglove Python SDK](https://docs.foxglove.dev/docs/getting-started/python).
