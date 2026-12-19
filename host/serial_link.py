"""Shared serial port helpers for the Virtual Laser Pointer host scripts.

Centralizes serial port opening, line-buffered ASCII framing with high-resolution
host timestamps, and wrapping sequence-gap arithmetic so logger.py, pointer.py,
and analysis tools all interpret the STM32 stream identically.
"""

import time
import serial


def open_port(port, baud=115200):
    """Open the ST-LINK Virtual COM port with a short read timeout (100 ms)."""
    return serial.Serial(port, baud, timeout=0.1)


def lines(ser):
    """Yield (t_host, line) forever from an open serial port.

    Accumulates raw chunks from the OS buffer, splits on '\\n' so incomplete
    trailing fragments stay buffered until completed, and yields empty lines
    on read timeout so callers can poll keyboard input or stop timers cleanly.
    """
    buf = b""
    while True:
        chunk = ser.read(ser.in_waiting or 1)
        if not chunk:
            yield time.perf_counter(), ""
            continue
        buf += chunk
        *done, buf = buf.split(b"\n")
        now = time.perf_counter()
        for raw in done:
            yield now, raw.decode("ascii", "replace").strip()


def seq_gap(prev, cur):
    """Return how many samples were lost between two wrapping seq counters (0..999)."""
    return (cur - prev - 1) % 1000
