"""Log the STM32 serial stream to CSV and forward single-key commands.

Records every incoming line prefixed with a monotonic host timestamp
(time.perf_counter()), prints I/S/E status messages live to the terminal,
forwards keyboard presses straight to the STM32 without needing Enter, and
prints a stream integrity summary (sample count, lost samples, measured rate)
on exit.

Usage:
    uv run logger.py COM4 -o logs/v1_static.csv --seconds 30 --send m
"""

import argparse
import os
import sys
import time

try:
    import msvcrt
except ImportError:
    msvcrt = None

from serial_link import lines, open_port, seq_gap


def poll_key():
    """Return a single pressed ASCII key on Windows without blocking, or None."""
    if msvcrt is None or not msvcrt.kbhit():
        return None
    ch = msvcrt.getwch()
    if ch == "\x03":  # Ctrl+C
        raise KeyboardInterrupt
    return ch


def main():
    """Parse CLI arguments, stream serial lines to CSV, and report summary stats."""
    parser = argparse.ArgumentParser(description="Log STM32 UART stream to CSV.")
    parser.add_argument("port", help="Serial port (e.g. COM4)")
    parser.add_argument("-b", "--baud", type=int, default=115200, help="Baud rate")
    parser.add_argument("-o", "--out", required=True, help="Output CSV path")
    parser.add_argument(
        "--seconds",
        type=float,
        default=0.0,
        help="Recording duration in seconds (0 = until Ctrl+C)",
    )
    parser.add_argument(
        "--send",
        default="",
        help="Optional command keys to send immediately after opening (e.g. 'm' for log mode)",
    )
    args = parser.parse_args()

    out_dir = os.path.dirname(args.out)
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)

    stream_count = 0
    lost_samples = 0
    prev_seq = None
    t_first = None
    t_last = None
    t_start = time.perf_counter()

    print(f"Logging {args.port} @ {args.baud} -> {args.out}")
    if msvcrt is not None:
        print("Press command keys (a/b/m/c/r/l/s/z/h) directly; Ctrl+C to stop.")
    else:
        print("Press Ctrl+C to stop.")

    try:
        with open_port(args.port, args.baud) as ser, open(
            args.out, "w", encoding="ascii", newline="\n"
        ) as f:
            ser.reset_input_buffer()
            if args.send:
                ser.write(args.send.encode("ascii"))

            first_line = True

            for t_host, line in lines(ser):
                key = poll_key()
                if key is not None and key.isascii():
                    ser.write(key.encode("ascii"))

                if args.seconds > 0.0 and (time.perf_counter() - t_start) >= args.seconds:
                    break

                if not line:
                    continue

                # Discard the very first fragment if the port opened mid-line.
                if first_line:
                    first_line = False
                    if not line.startswith(("P,", "R,", "I,", "S,", "E,")):
                        continue

                f.write(f"{t_host:.6f},{line}\n")

                parts = line.split(",")
                kind = parts[0]
                if kind in ("I", "S", "E"):
                    print(line)
                elif kind in ("P", "R") and len(parts) >= 2 and parts[1].isdigit():
                    seq = int(parts[1])
                    if prev_seq is not None:
                        lost_samples += seq_gap(prev_seq, seq)
                    prev_seq = seq
                    if t_first is None:
                        t_first = t_host
                    t_last = t_host
                    stream_count += 1
    except KeyboardInterrupt:
        pass

    print("\n--- Summary ---")
    print(f"Stream lines (P/R): {stream_count}")
    print(f"Lost samples:       {lost_samples}")
    if stream_count >= 2 and t_last > t_first:
        dt = t_last - t_first
        rate = (stream_count - 1) / dt
        print(f"Duration:           {dt:.2f} s")
        print(f"Measured rate:      {rate:.2f} Hz")
    else:
        print("Measured rate:      n/a")


if __name__ == "__main__":
    sys.exit(main())
