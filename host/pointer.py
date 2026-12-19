"""Live Virtual Laser Pointer overlay and interactive console (D13).

Draws a glowing red laser dot in a frameless, translucent, always-on-top,
click-through PySide6 window so presentation slides underneath stay clickable.
A background QThread reads P/I/S/E lines from the STM32 over USART2 and emits
thread-safe Qt signals to update the overlay, while a console input thread lets
you send single-character commands (a/b/m/c/r/l/s/z/h) or press q to quit.

Includes a --cursor fallback mode that drives the Windows OS mouse cursor
directly via Win32 SetCursorPos if an external projector has overlay quirks.

Usage:
    uv run pointer.py COM4
    uv run pointer.py COM4 --screen 1 --radius 10 --hud
    uv run pointer.py --list-screens
"""

import argparse
import ctypes
import sys
import threading

try:
    import msvcrt
except ImportError:
    msvcrt = None

from serial_link import lines, open_port, seq_gap


def run_cursor_mode(port, baud):
    """Fallback mode (D13): move the Windows OS cursor directly without Qt."""
    if sys.platform != "win32":
        print("--cursor fallback uses Win32 SetCursorPos and is Windows-only.")
        return 1

    user32 = ctypes.windll.user32
    width = user32.GetSystemMetrics(0)
    height = user32.GetSystemMetrics(1)
    print(f"Cursor fallback active on {width}x{height} primary screen. Ctrl+C to stop.")

    try:
        with open_port(port, baud) as ser:
            ser.reset_input_buffer()
            for _, line in lines(ser):
                if msvcrt is not None and msvcrt.kbhit():
                    ch = msvcrt.getwch()
                    if ch in ("\x03", "q"):
                        break
                    if ch.isascii():
                        ser.write(ch.encode("ascii"))
                if not line:
                    continue
                parts = line.split(",")
                if parts[0] in ("I", "S", "E"):
                    print(line)
                elif parts[0] == "P" and len(parts) >= 5:
                    try:
                        x = int(parts[2])
                        y = int(parts[3])
                        flags = int(parts[4])
                    except ValueError:
                        continue
                    if flags & 1:
                        px = int((x + 1000) / 2000.0 * width)
                        py = int((1000 - y) / 2000.0 * height)
                        user32.SetCursorPos(px, py)
    except KeyboardInterrupt:
        pass
    return 0


def run_overlay_mode(args):
    """Launch the PySide6 click-through laser dot overlay and console threads."""
    from PySide6.QtCore import QPoint, QThread, Qt, Signal
    from PySide6.QtGui import QColor, QFont, QPainter, QRadialGradient
    from PySide6.QtWidgets import QApplication, QWidget

    app = QApplication(sys.argv)
    screens = app.screens()

    if args.list_screens:
        for idx, scr in enumerate(screens):
            g = scr.geometry()
            print(f"[{idx}] {scr.name()}: {g.width()}x{g.height()} at ({g.x()}, {g.y()})")
        return 0

    if not args.port:
        print("Error: serial port argument is required (e.g. COM4).")
        return 2

    if args.screen < 0 or args.screen >= len(screens):
        print(f"Error: screen index {args.screen} out of range (0..{len(screens) - 1}).")
        return 2

    class Overlay(QWidget):
        """Full-screen transparent click-through widget that draws the laser dot."""

        def __init__(self, screen, radius, show_hud):
            super().__init__(
                None,
                Qt.FramelessWindowHint
                | Qt.WindowStaysOnTopHint
                | Qt.Tool
                | Qt.WindowTransparentForInput,
            )
            self.setAttribute(Qt.WA_TranslucentBackground)
            self.setAttribute(Qt.WA_ShowWithoutActivating)
            self.setGeometry(screen.geometry())  # Logical px: DPI-safe
            self.radius = radius
            self.show_hud = show_hud
            self.dot = None
            self.algo_label = "A"
            self.status_text = "Starting..."

        def on_position(self, x, y, flags):
            """Slot receiving normalized (x, y) in [-1000, 1000] from the reader thread."""
            self.algo_label = "B" if (flags & 2) else "A"
            self.status_text = f"Algo {self.algo_label}"
            if not (flags & 1):
                self.dot = None
            else:
                g = self.geometry()
                # Protocol +y points up; Qt pixel y points down.
                px = int((x + 1000) / 2000.0 * g.width())
                py = int((1000 - y) / 2000.0 * g.height())
                self.dot = QPoint(px, py)
            self.update()

        def on_status(self, line):
            """Slot for I/S/E messages: print to console and hide dot on sleep/calib."""
            print(line, flush=True)
            if line.startswith("I,sleep"):
                self.dot = None
                self.status_text = "SLEEP (Stop 2)"
                self.update()
            elif line.startswith("I,calib,start") or line.startswith("I,calib,fail"):
                self.dot = None
                self.status_text = "CALIBRATING..."
                self.update()
            elif line.startswith("I,mode,log"):
                self.dot = None
                self.status_text = "LOG MODE"
                self.update()
            elif line.startswith("I,wake"):
                self.status_text = f"Algo {self.algo_label}"
                self.update()

        def paintEvent(self, event):
            """Paint the glowing red laser dot (and optional corner HUD badge)."""
            p = QPainter(self)
            p.setRenderHint(QPainter.Antialiasing)

            if self.dot is not None:
                # Outer soft laser halo + bright inner core.
                halo_r = self.radius * 2.2
                grad = QRadialGradient(self.dot, halo_r)
                grad.setColorAt(0.0, QColor(255, 60, 60, 235))
                grad.setColorAt(0.45, QColor(255, 0, 0, 180))
                grad.setColorAt(1.0, QColor(255, 0, 0, 0))
                p.setPen(Qt.NoPen)
                p.setBrush(grad)
                p.drawEllipse(self.dot, int(halo_r), int(halo_r))

                p.setBrush(QColor(255, 220, 220, 240))
                core_r = max(2, self.radius // 3)
                p.drawEllipse(self.dot, core_r, core_r)

            if self.show_hud:
                p.setPen(Qt.NoPen)
                p.setBrush(QColor(20, 20, 20, 150))
                p.drawRoundedRect(14, 14, 150, 32, 6, 6)
                p.setPen(QColor(255, 255, 255, 230))
                p.setFont(QFont("Consolas", 11))
                p.drawText(24, 35, self.status_text)

    class SerialReader(QThread):
        """Background thread reading UART lines and emitting Qt signals."""

        position_received = Signal(int, int, int)
        status_received = Signal(str)
        closed = Signal(str)

        def __init__(self, ser):
            super().__init__()
            self.ser = ser
            self._stop = threading.Event()
            self.lost_total = 0

        def stop(self):
            """Signal the reader loop to exit cleanly."""
            self._stop.set()

        def run(self):
            """Read framed lines from the serial port until stopped or disconnected."""
            prev_seq = None
            try:
                for _, line in lines(self.ser):
                    if self._stop.is_set():
                        break
                    if not line:
                        continue
                    parts = line.split(",")
                    kind = parts[0]
                    if kind == "P" and len(parts) >= 5:
                        try:
                            seq = int(parts[1])
                            x = int(parts[2])
                            y = int(parts[3])
                            flags = int(parts[4])
                        except ValueError:
                            continue
                        if prev_seq is not None:
                            gap = seq_gap(prev_seq, seq)
                            if gap > 0:
                                self.lost_total += gap
                        prev_seq = seq
                        self.position_received.emit(x, y, flags)
                    elif kind in ("I", "S", "E"):
                        self.status_received.emit(line)
            except Exception as exc:
                self.closed.emit(f"Serial error: {exc}")

    ser = open_port(args.port, args.baud)
    ser.reset_input_buffer()
    ser_lock = threading.Lock()

    overlay = Overlay(screens[args.screen], radius=args.radius, show_hud=args.hud)
    reader = SerialReader(ser)
    reader.position_received.connect(overlay.on_position)
    reader.status_received.connect(overlay.on_status)
    reader.closed.connect(lambda msg: (print(msg, flush=True), app.quit()))

    stop_console = threading.Event()

    def console_loop():
        """Read single keystrokes from the terminal and send them as UART commands."""
        print(
            f"Connected to {args.port} @ {args.baud} on screen [{args.screen}].\n"
            "Keys: a/b=algo, r=recenter, l=laser, c=cal, m=log, s=stats, z=sleep, h=help, q=quit",
            flush=True,
        )
        while not stop_console.is_set():
            if msvcrt is not None:
                if not msvcrt.kbhit():
                    stop_console.wait(0.03)
                    continue
                ch = msvcrt.getwch()
            else:
                ch = sys.stdin.read(1)
                if not ch:
                    break

            if ch in ("\x03", "q", "Q"):
                app.quit()
                break
            if ch.isascii():
                with ser_lock:
                    try:
                        ser.write(ch.encode("ascii"))
                    except Exception:
                        break

    console_thread = threading.Thread(target=console_loop, daemon=True)
    overlay.show()
    reader.start()
    console_thread.start()

    try:
        rc = app.exec()
    finally:
        stop_console.set()
        reader.stop()
        reader.wait(1000)
        ser.close()
        if reader.lost_total > 0:
            print(f"Total lost P-line samples: {reader.lost_total}")
    return rc


def main():
    """Parse CLI options and launch either the Qt overlay or OS cursor fallback."""
    parser = argparse.ArgumentParser(description="Virtual Laser Pointer PC overlay.")
    parser.add_argument("port", nargs="?", help="Serial port (e.g. COM4)")
    parser.add_argument("-b", "--baud", type=int, default=115200, help="Baud rate")
    parser.add_argument("--screen", type=int, default=0, help="Target monitor index (0 = primary)")
    parser.add_argument("--radius", type=int, default=9, help="Laser dot core radius in logical px")
    parser.add_argument("--hud", action="store_true", help="Show a small corner mode badge")
    parser.add_argument("--list-screens", action="store_true", help="List available monitors and exit")
    parser.add_argument("--cursor", action="store_true", help="Fallback: move OS mouse cursor instead")
    args = parser.parse_args()

    if args.cursor:
        if not args.port:
            parser.error("serial port is required in --cursor mode")
        return run_cursor_mode(args.port, args.baud)
    return run_overlay_mode(args)


if __name__ == "__main__":
    sys.exit(main())
