# guanlog

Header-only C++17 telemetry for PROS V5 with serial streaming and microSD logging.
No LemLib dependency.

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

The template installs `include/guanlog/*.hpp` and the example and docs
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

## Read live telemetry

Run the instrumented program and connect the Brain or paired V5 controller to
the computer with a USB data cable. In an interactive terminal, run:

```sh
pros terminal v5 --no-banner
```

Look for `GT1,...` lines. Omit `--raw` so PROS decodes the V5 framing. Keep other
console messages on separate lines. When connecting through a controller with
PROS CLI 3.5.6, use automatic V5 device selection to enable its wireless transport.

Start with a few channels at 10 Hz and measure radio throughput and drop counts.
Use a direct USB connection to the Brain for a baseline test.

## Telemetry format

Serial output and `.gt1` recordings use `GT1,<uint32 milliseconds>,<uint32 sequence>,<name>,<finite double>\n`.
Timestamps are milliseconds since boot and wrap at 32 bits. Keep recordings from
each boot in a separate file. Use the drop counters to assess capture completeness.

## Development

`make test` runs C++ buffer tests with ASan/UBSan and Python template tests.
`make template` creates a reproducible ZIP and SHA256 checksum in `dist/`.
`python scripts/test_template.py /tmp/new-consumer dist/guanlog@0.1.0.zip`
installs with real Conductor and builds a disposable consumer via `pros make`.
Requires PROS CLI and its ARM toolchain on PATH; no upload is performed.

[PROS wireless support](https://pros.cs.purdue.edu/v5/tutorials/topical/wireless-upload.html) ·
[PROS controller terminal implementation](https://github.com/purduesigbots/pros-cli/blob/3.5.6/pros/cli/terminal.py)
