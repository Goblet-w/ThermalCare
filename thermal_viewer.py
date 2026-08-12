import argparse
import math
import pathlib
import queue
import sys
import threading
import time
from dataclasses import dataclass

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation

from thermal_recording import RecordingError, inspect_recording, iter_recorded_frames


FRAME_ROWS = 24
FRAME_COLS = 32
FRAME_PIXELS = FRAME_ROWS * FRAME_COLS
IMAGE_CENTER_X = (FRAME_COLS - 1) * 0.5
IMAGE_CENTER_Y = (FRAME_ROWS - 1) * 0.5
DEFAULT_DEADBAND_PIXELS = 1.5


def parse_frame(line: bytes) -> np.ndarray | None:
    """Parse one CSV line into a 24x32 temperature frame."""
    text = line.decode("ascii", errors="ignore").strip()
    if not text or text.startswith("#"):
        return None

    fields = text.split(",")
    if len(fields) != FRAME_PIXELS:
        return None
    try:
        values = np.asarray([float(field) for field in fields], dtype=np.float32)
    except ValueError:
        return None
    if not np.isfinite(values).all():
        return None
    return values.reshape(FRAME_ROWS, FRAME_COLS)


def available_ports():
    try:
        from serial.tools import list_ports
    except ImportError as exc:
        raise RuntimeError(
            "pyserial is not installed. Run: python -m pip install pyserial"
        ) from exc
    return sorted(list_ports.comports(), key=lambda item: item.device)


def select_port(requested: str | None) -> str:
    ports = available_ports()
    if requested:
        return requested
    if len(ports) == 1:
        return ports[0].device
    if not ports:
        raise RuntimeError("No serial ports found. Connect the ESP32 and try again.")

    choices = "\n".join(f"  {p.device}: {p.description}" for p in ports)
    raise RuntimeError(
        "Multiple serial ports found. Choose one with --port COMx:\n" + choices
    )


@dataclass
class FramePacket:
    values: np.ndarray
    timestamp: float


class SerialFrameReader(threading.Thread):
    def __init__(
        self,
        port: str,
        baud: int,
        output: queue.Queue[FramePacket],
        startup_command: str | None = None,
    ):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.output = output
        self.startup_command = startup_command
        self.stop_event = threading.Event()
        self.error: Exception | None = None
        self.serial = None

    def run(self):
        try:
            import serial

            self.serial = serial.Serial(self.port, self.baud, timeout=1)
            self.serial.reset_input_buffer()
            next_command_time = time.monotonic() + 1.5
            command_attempts = 0

            while not self.stop_event.is_set():
                if (
                    self.startup_command
                    and command_attempts < 4
                    and time.monotonic() >= next_command_time
                ):
                    self.serial.write((self.startup_command + "\n").encode("ascii"))
                    command_attempts += 1
                    next_command_time = time.monotonic() + 1.5
                frame = parse_frame(self.serial.readline())
                if frame is None:
                    continue
                packet = FramePacket(frame, time.monotonic())
                try:
                    self.output.put_nowait(packet)
                except queue.Full:
                    try:
                        self.output.get_nowait()
                    except queue.Empty:
                        pass
                    self.output.put_nowait(packet)
        except Exception as exc:
            self.error = exc
        finally:
            if self.serial is not None and self.serial.is_open:
                self.serial.close()

    def stop(self):
        self.stop_event.set()


class DemoFrameReader(threading.Thread):
    def __init__(self, output: queue.Queue[FramePacket], rate_hz: float = 4.0):
        super().__init__(daemon=True)
        self.output = output
        self.rate_hz = rate_hz
        self.stop_event = threading.Event()
        self.error = None

    def run(self):
        rows, cols = np.mgrid[0:FRAME_ROWS, 0:FRAME_COLS]
        started = time.monotonic()
        while not self.stop_event.wait(1.0 / self.rate_hz):
            now = time.monotonic()
            phase = now - started
            cx = 16 + 7 * math.sin(phase * 0.55)
            cy = 12 + 5 * math.cos(phase * 0.42)
            hot = 13 * np.exp(-(((cols - cx) / 4) ** 2 + ((rows - cy) / 6) ** 2))
            frame = (22.5 + hot + np.random.default_rng().normal(0, 0.08, hot.shape))
            packet = FramePacket(frame.astype(np.float32), now)
            try:
                self.output.put_nowait(packet)
            except queue.Full:
                try:
                    self.output.get_nowait()
                except queue.Empty:
                    pass
                self.output.put_nowait(packet)

    def stop(self):
        self.stop_event.set()


class RecordingFrameReader(threading.Thread):
    def __init__(
        self,
        path: pathlib.Path,
        output: queue.Queue[FramePacket],
        speed: float = 1.0,
        loop: bool = False,
    ):
        super().__init__(daemon=True)
        self.path = path
        self.output = output
        self.speed = speed
        self.loop = loop
        self.stop_event = threading.Event()
        self.error: Exception | None = None

    def run(self):
        try:
            while not self.stop_event.is_set():
                previous_millis = None
                frames_read = 0
                for recorded in iter_recorded_frames(self.path, strict=False):
                    if self.stop_event.is_set():
                        return
                    if previous_millis is not None:
                        delta_ms = (recorded.device_millis - previous_millis) & 0xFFFFFFFF
                        delay = min(delta_ms / 1000.0 / self.speed, 5.0)
                        if self.stop_event.wait(delay):
                            return
                    previous_millis = recorded.device_millis
                    frames_read += 1
                    packet = FramePacket(recorded.temperatures, time.monotonic())
                    try:
                        self.output.put_nowait(packet)
                    except queue.Full:
                        try:
                            self.output.get_nowait()
                        except queue.Empty:
                            pass
                        self.output.put_nowait(packet)
                if not self.loop or frames_read == 0:
                    return
        except Exception as exc:
            self.error = exc

    def stop(self):
        self.stop_event.set()


class ThermalViewer:
    def __init__(
        self,
        reader,
        source_name: str,
        fixed_min: float | None,
        fixed_max: float | None,
        pan_direction: float,
        tilt_direction: float,
        print_direction: bool,
        rotate_ccw: bool,
    ):
        self.reader = reader
        self.source_name = source_name
        self.fixed_min = fixed_min
        self.fixed_max = fixed_max
        self.queue = reader.output
        self.last_packet: FramePacket | None = None
        self.last_frame_time: float | None = None
        self.fps = 0.0
        self.display_min: float | None = fixed_min
        self.display_max: float | None = fixed_max
        self.pan_direction = pan_direction
        self.tilt_direction = tilt_direction
        self.print_direction = print_direction
        self.rotate_ccw = rotate_ccw
        self.display_rows = FRAME_COLS if rotate_ccw else FRAME_ROWS
        self.display_cols = FRAME_ROWS if rotate_ccw else FRAME_COLS
        self.center_x = (self.display_cols - 1) * 0.5
        self.center_y = (self.display_rows - 1) * 0.5

        self.fig, self.ax = plt.subplots(figsize=(10, 7))
        self.fig.canvas.manager.set_window_title("MLX90640 Thermal Viewer")
        initial = np.full(
            (self.display_rows, self.display_cols), 25.0, dtype=np.float32
        )
        self.image = self.ax.imshow(
            initial,
            cmap="inferno",
            interpolation="nearest",
            origin="upper",
            vmin=fixed_min if fixed_min is not None else 20.0,
            vmax=fixed_max if fixed_max is not None else 40.0,
        )
        self.max_marker, = self.ax.plot([], [], "+", color="cyan", markersize=14,
                                        markeredgewidth=2)
        self.center_marker, = self.ax.plot(
            [self.center_x], [self.center_y], "x", color="white",
            markersize=10, markeredgewidth=1.5,
        )
        self.direction_line, = self.ax.plot(
            [], [], color="white", linewidth=1.5, marker="o",
            markersize=4, alpha=0.9,
        )
        self.colorbar = self.fig.colorbar(self.image, ax=self.ax, pad=0.03)
        self.colorbar.set_label("Temperature (degC)")
        self.ax.set_xlabel("Column")
        self.ax.set_ylabel("Row")
        self.ax.set_xticks(np.arange(0, self.display_cols, 4))
        self.ax.set_yticks(np.arange(0, self.display_rows, 4))
        self.status = self.ax.set_title(f"{source_name} | Waiting for a frame...")
        self.fig.tight_layout()
        self.fig.canvas.mpl_connect("close_event", self._on_close)
        self.animation = FuncAnimation(
            self.fig, self._update, interval=50, blit=False, cache_frame_data=False
        )

    def _latest_packet(self) -> FramePacket | None:
        latest = None
        while True:
            try:
                latest = self.queue.get_nowait()
            except queue.Empty:
                return latest

    def _update_scale(self, frame: np.ndarray):
        target_min, target_max = np.nanpercentile(frame, [2, 98])
        if target_max - target_min < 2.0:
            center = (target_min + target_max) / 2
            target_min, target_max = center - 1.0, center + 1.0

        alpha = 0.2
        if self.fixed_min is None:
            self.display_min = (
                float(target_min)
                if self.display_min is None
                else (1 - alpha) * self.display_min + alpha * float(target_min)
            )
        if self.fixed_max is None:
            self.display_max = (
                float(target_max)
                if self.display_max is None
                else (1 - alpha) * self.display_max + alpha * float(target_max)
            )
        self.image.set_clim(self.display_min, self.display_max)

    def _update(self, _):
        if self.reader.error is not None:
            self.status.set_text(f"{self.source_name} | ERROR: {self.reader.error}")
            return self.image, self.max_marker, self.center_marker, self.direction_line, self.status

        packet = self._latest_packet()
        if packet is None:
            return self.image, self.max_marker, self.center_marker, self.direction_line, self.status

        frame = packet.values
        display_frame = np.rot90(frame, 1) if self.rotate_ccw else frame
        self.image.set_data(display_frame)
        self._update_scale(display_frame)

        max_row, max_col = np.unravel_index(
            np.nanargmax(display_frame), display_frame.shape
        )
        self.max_marker.set_data([max_col], [max_row])
        self.direction_line.set_data(
            [self.center_x, max_col], [self.center_y, max_row]
        )

        error_x = float(max_col) - self.center_x
        error_y = float(max_row) - self.center_y
        pan_correction = self.pan_direction * error_x
        tilt_correction = self.tilt_direction * error_y

        def direction(value: float) -> str:
            if abs(value) <= DEFAULT_DEADBAND_PIXELS:
                return "HOLD"
            return "INCREASE" if value > 0 else "DECREASE"

        image_x = "CENTER" if abs(error_x) <= DEFAULT_DEADBAND_PIXELS else (
            "RIGHT" if error_x > 0 else "LEFT"
        )
        image_y = "CENTER" if abs(error_y) <= DEFAULT_DEADBAND_PIXELS else (
            "DOWN" if error_y > 0 else "UP"
        )
        if self.print_direction:
            print(
                f"[MOVE] hot=({max_col:02d},{max_row:02d}) "
                f"error=({error_x:+.1f},{error_y:+.1f}) "
                f"image={image_x}/{image_y} "
                f"servo_pulse=pan:{direction(pan_correction)} "
                f"tilt:{direction(tilt_correction)}",
                flush=True,
            )

        if self.last_frame_time is not None:
            instantaneous = 1.0 / max(packet.timestamp - self.last_frame_time, 1e-6)
            self.fps = instantaneous if self.fps == 0 else self.fps * 0.8 + instantaneous * 0.2
        self.last_frame_time = packet.timestamp
        self.last_packet = packet

        self.status.set_text(
            f"{self.source_name} | {self.fps:.1f} FPS | "
            f"min {np.nanmin(display_frame):.2f} | "
            f"mean {np.nanmean(display_frame):.2f} | "
            f"max {np.nanmax(display_frame):.2f} degC"
        )
        return self.image, self.max_marker, self.center_marker, self.direction_line, self.status

    def _on_close(self, _):
        self.reader.stop()

    def show(self):
        self.reader.start()
        plt.show()
        self.reader.stop()
        self.reader.join(timeout=2)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Display MLX90640 CSV frames from an ESP32 serial port."
    )
    parser.add_argument("--port", help="Serial port, for example COM5")
    parser.add_argument("--baud", type=int, default=921600, help="Serial baud rate")
    parser.add_argument("--vmin", type=float, help="Fixed color scale minimum")
    parser.add_argument("--vmax", type=float, help="Fixed color scale maximum")
    parser.add_argument(
        "--pan-direction", type=float, choices=(-1.0, 1.0), default=-1.0,
        help="Servo pulse correction sign for pan (default: -1)",
    )
    parser.add_argument(
        "--tilt-direction", type=float, choices=(-1.0, 1.0), default=-1.0,
        help="Servo pulse correction sign for tilt (default: -1)",
    )
    parser.add_argument(
        "--print-direction", action="store_true",
        help="Print hotspot error and servo correction direction",
    )
    parser.add_argument(
        "--manual-stream", action="store_true",
        help="Send the v command after opening manual_debug firmware",
    )
    parser.add_argument(
        "--rotate-ccw", action="store_true",
        help="Rotate the displayed frame for the camera mounting orientation",
    )
    parser.add_argument("--demo", action="store_true", help="Use generated demo frames")
    parser.add_argument("--file", type=pathlib.Path, help="Play a downloaded TCIR file")
    parser.add_argument(
        "--speed", type=float, default=1.0,
        help="TCIR playback speed multiplier (default: 1.0)",
    )
    parser.add_argument("--loop", action="store_true", help="Loop TCIR playback")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.vmin is not None and args.vmax is not None and args.vmin >= args.vmax:
        print("ERROR: --vmin must be lower than --vmax", file=sys.stderr)
        return 2
    if args.demo and args.file:
        print("ERROR: --demo and --file cannot be used together", file=sys.stderr)
        return 2
    if args.speed <= 0:
        print("ERROR: --speed must be greater than zero", file=sys.stderr)
        return 2

    frames: queue.Queue[FramePacket] = queue.Queue(maxsize=2)
    try:
        if args.file:
            metadata, frame_count = inspect_recording(args.file, strict=False)
            if (metadata.rows, metadata.cols) != (FRAME_ROWS, FRAME_COLS):
                raise RuntimeError(
                    f"Unsupported recording size: {metadata.cols}x{metadata.rows}"
                )
            reader = RecordingFrameReader(args.file, frames, args.speed, args.loop)
            source_name = f"{args.file.name} | {frame_count} frames | {args.speed:g}x"
        elif args.demo:
            reader = DemoFrameReader(frames)
            source_name = "Demo"
        else:
            port = select_port(args.port)
            reader = SerialFrameReader(
                port,
                args.baud,
                frames,
                startup_command="v" if args.manual_stream else None,
            )
            source_name = f"{port} @ {args.baud}"
    except (OSError, RuntimeError, RecordingError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    ThermalViewer(
        reader,
        source_name,
        args.vmin,
        args.vmax,
        args.pan_direction,
        args.tilt_direction,
        args.print_direction,
        args.rotate_ccw,
    ).show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
