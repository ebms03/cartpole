import argparse
import datetime
import sys
import time
import serial
from pathlib import Path


BALANCE_COLUMNS = (
    "t_us,x_m,x_dot_m_s,theta_raw_rad,theta_rad,theta_dot_rad_s,u_m_s2,"
    "accel_steps_s2,dt_us"
)


def data_column_count(line):
    """Return the number of fields for a numeric CSV line, else None."""
    parts = line.split(b",")
    if len(parts) < 2 or not parts[0].isdigit():
        return None
    try:
        for part in parts[1:]:
            float(part)
    except ValueError:
        return None
    return len(parts)


def default_columns(ncols):
    if ncols == 9:
        return BALANCE_COLUMNS
    names = ",".join(f"v{i}" for i in range(1, ncols))
    return f"t_us,{names}"


def main():
    parser = argparse.ArgumentParser(
        description="Capture the cartpole serial CSV stream to a file."
    )
    parser.add_argument(
        "--port", help="Serial port, e.g. COM5 or /dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--duration", type=float, help="stop after N seconds")
    parser.add_argument("--columns", help="override the expected CSV column header")
    args = parser.parse_args()

    timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    output = Path("logs") / f"cartpole_{timestamp}.csv"
    output.parent.mkdir(parents=True, exist_ok=True)

    ser = serial.Serial(args.port, baudrate=args.baud, timeout=1)

    start = time.monotonic()
    total_bytes = 0
    samples = 0
    malformed = 0
    pending = bytearray()
    last_flush = time.monotonic()
    first_line = True
    header_written = False
    column_count = None
    version_written = False
    params_written = False
    drop_baseline = None
    last_dropped_since_boot = None
    event_drop_baseline = None
    last_events_dropped_since_boot = None
    data_started_at = None

    print(f"Logging {args.port} at {args.baud} baud to {output}")
    print("Press Ctrl+C to stop.")

    try:
        with ser, output.open("wb") as out:
            out.write(
                (
                    f"# captured {datetime.datetime.now().isoformat()} "
                    f"port={args.port} baud={args.baud}\n"
                ).encode()
            )
            if args.columns:
                column_count = len(args.columns.split(","))
                out.write(f"# format: {args.columns}\n".encode())
                out.write(args.columns.encode() + b"\n")
                header_written = True
            out.flush()

            while True:
                if args.duration is not None:
                    if time.monotonic() - start >= args.duration:
                        break

                chunk = ser.read(4096)
                if not chunk:
                    if time.monotonic() - last_flush >= 0.5:
                        out.flush()
                        last_flush = time.monotonic()
                    continue

                total_bytes += len(chunk)
                pending.extend(chunk)

                while True:
                    newline = pending.find(b"\n")
                    if newline < 0:
                        break
                    line = bytes(pending[:newline]).rstrip(b"\r")
                    del pending[: newline + 1]
                    if not line:
                        continue

                    if line.startswith(b"# columns:"):
                        if not header_written:
                            columns = line.split(b":", 1)[1].strip().decode()
                            out.write(f"# format: {columns}\n".encode())
                            out.write(columns.encode() + b"\n")
                            header_written = True
                            column_count = len(columns.split(","))
                        continue

                    if line.startswith(b"# cartpole log"):
                        if not version_written:
                            out.write(line + b"\n")
                            version_written = True
                        continue

                    if line.startswith(b"# params:"):
                        if not params_written:
                            out.write(line + b"\n")
                            params_written = True
                        continue

                    if line.startswith(b"# dropped_since_boot="):
                        try:
                            dropped = int(line.split(b"=", 1)[1])
                        except ValueError:
                            continue
                        if drop_baseline is None:
                            drop_baseline = dropped
                        if dropped != last_dropped_since_boot:
                            out.write(
                                f"# dropped_since_boot={dropped}\n".encode()
                            )
                            out.write(
                                f"# dropped_since_capture={dropped - drop_baseline}\n".encode()
                            )
                            last_dropped_since_boot = dropped
                        continue

                    if line.startswith(b"# events_dropped_since_boot="):
                        try:
                            dropped = int(line.split(b"=", 1)[1])
                        except ValueError:
                            continue
                        if event_drop_baseline is None:
                            event_drop_baseline = dropped
                        if dropped != last_events_dropped_since_boot:
                            out.write(
                                f"# events_dropped_since_boot={dropped}\n".encode()
                            )
                            out.write(
                                (
                                    f"# events_dropped_since_capture="
                                    f"{dropped - event_drop_baseline}\n"
                                ).encode()
                            )
                            last_events_dropped_since_boot = dropped
                        continue

                    if line.startswith(b"#"):
                        out.write(line + b"\n")
                        continue

                    if line.startswith(b"t_us,"):
                        if not header_written:
                            out.write(line + b"\n")
                            header_written = True
                            column_count = len(line.split(b","))
                        continue

                    ncols = data_column_count(line)
                    if ncols is None:
                        continue

                    if first_line:
                        first_line = False
                        # Opening the port mid-stream can leave a partial
                        # first line. Drop it.
                        if not header_written:
                            continue

                    if not header_written:
                        if data_started_at is None:
                            data_started_at = time.monotonic()
                        if time.monotonic() - data_started_at < 3.0:
                            continue
                        print(
                            f"warning: no header received; assuming {ncols} columns",
                            file=sys.stderr,
                        )
                        columns = default_columns(ncols)
                        out.write(f"# format: {columns}\n".encode())
                        out.write(columns.encode() + b"\n")
                        header_written = True
                        column_count = ncols

                    if column_count is not None and ncols != column_count:
                        malformed += 1
                        continue

                    out.write(line + b"\n")
                    samples += 1

                # Avoid unbounded growth if the device emits a long
                # non-newline boot message.
                if len(pending) > 8192:
                    pending.clear()

                if time.monotonic() - last_flush >= 0.5:
                    out.flush()
                    last_flush = time.monotonic()
    except KeyboardInterrupt:
        pass

    elapsed = time.monotonic() - start
    print(
        f"Wrote {total_bytes} bytes, {samples} samples in {elapsed:.1f} s "
        f"to {output}"
    )
    if malformed:
        print(
            f"Skipped {malformed} lines with an unexpected column count.",
            file=sys.stderr,
        )


if __name__ == "__main__":
    main()
