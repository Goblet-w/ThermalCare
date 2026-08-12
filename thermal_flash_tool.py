"""Manage thermal recordings stored in ESP32 LittleFS."""

from __future__ import annotations

import argparse
import csv
import os
import pathlib
import sys
import time

from thermal_recording import RecordingError, inspect_recording, iter_recorded_frames


DEFAULT_BAUD = 921600


def available_ports():
    try:
        from serial.tools import list_ports
    except ImportError as exc:
        raise RuntimeError(
            "pyserial is not installed. Run: python -m pip install -r requirements.txt"
        ) from exc
    return sorted(list_ports.comports(), key=lambda item: item.device)


def select_port(requested: str | None) -> str:
    if requested:
        return requested
    ports = available_ports()
    if len(ports) == 1:
        return ports[0].device
    if not ports:
        raise RuntimeError("No serial ports found")
    choices = ", ".join(port.device for port in ports)
    raise RuntimeError(f"Multiple serial ports found ({choices}); use --port COMx")


class FlashRecorderClient:
    def __init__(self, port: str, baud: int):
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError(
                "pyserial is not installed. Run: python -m pip install -r requirements.txt"
            ) from exc

        self.serial = serial.Serial()
        self.serial.port = port
        self.serial.baudrate = baud
        self.serial.timeout = 2
        self.serial.write_timeout = 2
        self.serial.dtr = False
        self.serial.rts = False
        self.serial.open()
        time.sleep(0.3)

    def close(self):
        if self.serial.is_open:
            self.serial.close()

    def command(self, text: str):
        self.serial.write((text + "\n").encode("ascii"))
        self.serial.flush()

    def protocol_line(self, timeout: float = 5.0) -> str:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line = self.serial.readline().decode("ascii", errors="replace").strip()
            if line.startswith("@"):
                return line
        raise RuntimeError("Timed out waiting for ESP32 response")

    def stop_recording(self):
        self.command("STOP")
        while True:
            line = self.protocol_line()
            if line.startswith("@STOPPED") or line == "@STATUS,recording=0":
                return
            if line.startswith("@ERROR"):
                raise RuntimeError(line)

    def list_recordings(self) -> list[tuple[str, int]]:
        self.command("LIST")
        files: list[tuple[str, int]] = []
        while True:
            line = self.protocol_line()
            if line.startswith("@FILE,"):
                _, name, size = line.split(",", 2)
                files.append((name, int(size)))
            elif line.startswith("@LIST_END"):
                return files
            elif line.startswith("@ERROR"):
                raise RuntimeError(line)

    def status(self) -> str:
        self.command("STATUS")
        while True:
            line = self.protocol_line()
            if line.startswith("@STATUS") or line.startswith("@ERROR"):
                return line

    def download(self, name: str, destination: pathlib.Path) -> pathlib.Path:
        self.command(f"GET,{name}")
        while True:
            line = self.protocol_line(timeout=10)
            if line.startswith("@DATA,"):
                _, returned_name, size_text = line.split(",", 2)
                if returned_name != name:
                    raise RuntimeError("ESP32 returned an unexpected file")
                size = int(size_text)
                break
            if line.startswith("@ERROR"):
                raise RuntimeError(line)

        destination.parent.mkdir(parents=True, exist_ok=True)
        partial = destination.with_suffix(destination.suffix + ".part")
        remaining = size
        with partial.open("wb") as output:
            while remaining:
                block = self.serial.read(min(4096, remaining))
                if not block:
                    raise RuntimeError(f"Download stopped with {remaining} bytes remaining")
                output.write(block)
                remaining -= len(block)

        while True:
            line = self.protocol_line()
            if line == "@DATA_END":
                break
            if line.startswith("@ERROR"):
                raise RuntimeError(line)

        metadata, frames = inspect_recording(partial, strict=False)
        os.replace(partial, destination)
        duration = frames / metadata.frame_rate_hz if metadata.frame_rate_hz else 0
        print(
            f"Downloaded {destination} | {frames} frames | "
            f"{duration:.1f} s | {frames} recoverable CRC-valid frames"
        )
        return destination


def convert_to_csv(source: pathlib.Path, destination: pathlib.Path):
    metadata, _ = inspect_recording(source, strict=False)
    destination.parent.mkdir(parents=True, exist_ok=True)
    with destination.open("w", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(
            ["sequence", "device_millis"]
            + [f"t{index}" for index in range(metadata.rows * metadata.cols)]
        )
        for frame in iter_recorded_frames(source, strict=False):
            writer.writerow(
                [frame.sequence, frame.device_millis]
                + [f"{value:.2f}" for value in frame.temperatures.flat]
            )
    print(f"Converted {source} -> {destination}")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="ESP32 serial port, for example COM6")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    subparsers = parser.add_subparsers(dest="action", required=True)

    subparsers.add_parser("status", help="Show recording and storage status")
    subparsers.add_parser("list", help="List recordings stored on the ESP32")
    subparsers.add_parser("stop", help="Stop and flush the current recording")
    subparsers.add_parser("start", help="Start a new recording session")

    download = subparsers.add_parser("download", help="Download recordings")
    download.add_argument("name", nargs="?", help="Recording name; omit with --all")
    download.add_argument("--all", action="store_true", help="Download every recording")
    download.add_argument("--output", type=pathlib.Path, default=pathlib.Path("recordings"))

    delete = subparsers.add_parser("delete", help="Delete one recording from ESP32")
    delete.add_argument("name")
    delete.add_argument("--yes", action="store_true")

    clear = subparsers.add_parser("clear", help="Delete every recording from ESP32")
    clear.add_argument("--yes", action="store_true")

    convert = subparsers.add_parser("convert", help="Convert TCIR to CSV")
    convert.add_argument("source", type=pathlib.Path)
    convert.add_argument("output", type=pathlib.Path, nargs="?")
    return parser


def main() -> int:
    args = build_parser().parse_args()
    if args.action == "convert":
        destination = args.output or args.source.with_suffix(".csv")
        try:
            convert_to_csv(args.source, destination)
        except (OSError, RecordingError) as exc:
            print(f"ERROR: {exc}", file=sys.stderr)
            return 1
        return 0

    try:
        port = select_port(args.port)
        client = FlashRecorderClient(port, args.baud)
        try:
            if args.action == "status":
                print(client.status())
            elif args.action == "list":
                for name, size in client.list_recordings():
                    print(f"{name:24} {size:10} bytes")
            elif args.action == "stop":
                client.stop_recording()
                print("Recording stopped and flushed")
            elif args.action == "start":
                client.command("START")
                print(client.protocol_line())
            elif args.action == "download":
                client.stop_recording()
                files = client.list_recordings()
                selected = files if args.all else [item for item in files if item[0] == args.name]
                if not selected:
                    raise RuntimeError("No matching recording; use the list command first")
                for name, _ in selected:
                    client.download(name, args.output / pathlib.Path(name).name)
            elif args.action == "delete":
                if not args.yes:
                    confirmation = input(f"Delete {args.name} from ESP32? [y/N] ")
                    if confirmation.lower() != "y":
                        return 0
                client.command(f"DELETE,{args.name}")
                print(client.protocol_line())
            elif args.action == "clear":
                if not args.yes:
                    confirmation = input("Delete every recording from ESP32? [y/N] ")
                    if confirmation.lower() != "y":
                        return 0
                client.stop_recording()
                files = client.list_recordings()
                for name, _ in files:
                    client.command(f"DELETE,{name}")
                    response = client.protocol_line()
                    if response != "@DELETED":
                        raise RuntimeError(f"Could not delete {name}: {response}")
                    print(f"Deleted {name}")
                print(f"Cleared {len(files)} recording(s); recording is stopped")
        finally:
            client.close()
    except (OSError, RuntimeError, RecordingError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
