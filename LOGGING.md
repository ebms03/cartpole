# Logging

The firmware emits a single line-oriented text stream over USB Serial/JTAG.
Datasamples are CSV rows; diagnostics are comments beginning with `#`. One
writer task on core 1 owns the USB TX peripheral, so samples and events are
serialized without competing for the port.

Logging is output-only: there is currently no runtime command channel for
changing levels, starting/stopping capture, or querying status.

## Stream format

A capture from boot starts like this:

```text
# cartpole log v3
# params: encoder_ticks_per_revolution=4096 control_period_us=500
# columns: t_us,x_m,x_dot_m_s,theta_raw_rad,theta_rad,theta_dot_rad_s,u_m_s2,accel_steps_s2,dt_us
# [info|179574] cartpole::__main: Embassy initialized!
# [info|181002] cartpole::__main: Stepper driver initialized!
# [info|183455] cartpole::__main: Encoder initialized!
408,0.000000,0.000000,0.012345,0.012201,0.004112,0.000000,0,500
# [info|408912] cartpole::control: mode Balance -> Off (theta=0.012 rad, x=0.0000 m, driver_enabled=false)
```

The header is repeated every 1000 received samples. The two device drop
counters are also emitted every 1000 received samples:

```text
# dropped_since_boot=0
# events_dropped_since_boot=0
```

`# dropped_since_boot` counts dropped datasamples. `# events_dropped_since_boot`
counts dropped diagnostic events. Both counters are cumulative since reset.
The capture script also adds `# dropped_since_capture` and
`# events_dropped_since_capture` when a counter changes.

## Datasample schema

The schema is fixed at version 3 (`LOG_VERSION` in `src/logging.rs`):

| Column | Units | Meaning |
| --- | --- | --- |
| `t_us` | µs | Control-tick start time from the monotonic `Instant` clock. |
| `x_m` | m | Cart position from the motion controller. |
| `x_dot_m_s` | m/s | Cart velocity from the motion controller. |
| `theta_raw_rad` | rad | Unfiltered calibrated encoder angle; zero is up, range is ±π. |
| `theta_rad` | rad | Filtered angle estimate; zero is up, range is ±π. |
| `theta_dot_rad_s` | rad/s | Filtered angular-velocity estimate. |
| `u_m_s2` | m/s² | Commanded cart acceleration before step conversion. |
| `accel_steps_s2` | steps/s² | Integer acceleration command computed for the motion controller; sent only when `driver_enabled` is true. |
| `dt_us` | µs | Actual time since the previous control tick. |

Floating-point fields are formatted with six decimal places; `t_us`,
`accel_steps_s2`, and `dt_us` are integers. The values come from
`src/bin/main.rs`; the queue and formatting live in `src/logging.rs`.

Because the schema is versioned, changing columns requires bumping
`LOG_VERSION` and updating `scripts/log_serial.py` and `scripts/plot_log.py`.

## Events

Any `log` record in the firmware is formatted as:

```text
# [level|t_us] target: message
```

- `level` is one of `error`, `warn`, `info`, `debug`, or `trace`.
- `t_us` is the event timestamp from the same `Instant` clock as sample
  `t_us`, so events can be aligned with datasamples.
- `target` identifies the source module or subsystem.
- Control characters are replaced with spaces.
- The complete event line is capped at 188 bytes of content; overflow is
  marked with `...` and a newline.

Events use a 16-slot queue and are drained by the writer between samples. If
the queue is full, the event is dropped and `events_dropped_since_boot` is
incremented.

Control-mode transitions are logged by `src/bin/main.rs` with target
`cartpole::control`, for example:

```text
# [info|408912] cartpole::control: mode Balance -> Off (theta=0.012 rad, x=0.0000 m, driver_enabled=false)
```

With the current hardcoded `driver_enabled = false`, the loop is forced to
`Off` on its first control tick, so only that initial transition is emitted.
Mode events will become useful once the driver-enable input is wired.

The logger is installed after `esp_rtos::start`. Earlier boot logs are not
captured. A panic bypasses the event queue and prints directly:

```text
# panic: <panic message>
```

Panic output may interleave with already-buffered serial traffic.

## Log-level configuration

`ESP_LOG` is read at compile time via `option_env!`, so changing it requires a
rebuild. The default is `info`.

Accepted global values: `off`, `error`, `warn`, `info`, `debug`, `trace`
(case-insensitive). Only a global level is supported: the first
comma-separated component is parsed, so per-target filters such as
`ESP_LOG=cartpole=debug` are not supported and fall back to `info`.

PowerShell example:

```powershell
$env:ESP_LOG = "debug"
cargo build --release
```

## Capturing and plotting

Capture to `logs/cartpole_<timestamp>.csv`:

```powershell
python scripts/log_serial.py --port COM4
python scripts/log_serial.py --port COM4 --duration 10
```

The default baud rate is 115200. The script still accepts `--baud`, but USB
Serial/JTAG does not use it as a UART baud rate. `--columns` can override the
expected CSV header if capture starts mid-stream. Samples with an unexpected
column count are skipped and reported at exit.

Plot a captured log:

```powershell
python scripts/plot_log.py logs/cartpole_20261203_235857.csv
python scripts/plot_log.py logs/cartpole_20261203_235857.csv --save logs/plot.png
```

The plot has six panels: angle (raw and filtered), angular velocity, cart
position, cart velocity, acceleration command, and control period. It also
marks `cartpole::control` mode changes on the angle and position panels and
prints sample duration, drop counts, and median/max `dt` and log gaps.
Comments and event lines are ignored by the CSV reader.

The `logs/` directory is ignored by Git.

## Limits and failure modes

- Datasample queue: 128 entries. A full queue drops the new sample and
  increments the sample drop counter.
- Event queue: 16 entries. A full queue drops the new event and increments the
  event drop counter.
- Writer line size: 192 bytes; batch buffer: 2048 bytes.
- USB write errors are ignored; the writer does not retry a failed write.
- The writer prioritizes draining events before samples, so a burst of logging
  can delay datasamples and eventually overflow the sample queue.
- Capture starting mid-stream may miss the initial header. The script waits up
  to three seconds for one and then assumes the current column count.

Relevant sources:

- `src/logging.rs` — datasample schema, formatter, both queues, line formatting, and writer.
- `src/event_log.rs` — `log` facade, level filter, and event formatting.
- `src/bin/main.rs` — sample construction, control-mode events, and logger init.
- `scripts/log_serial.py` — serial capture and drop baselines.
- `scripts/plot_log.py` — plotting and event markers.
