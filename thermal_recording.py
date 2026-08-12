"""Read and validate ThermalCare TCIR recording files."""

from __future__ import annotations

import dataclasses
import pathlib
import struct
import zlib
from collections.abc import Iterator

import numpy as np


FILE_HEADER = struct.Struct("<4sHHHHIII")
FRAME_HEADER = struct.Struct("<III")
CRC32 = struct.Struct("<I")
FILE_MAGIC = b"TCIR"
FRAME_MAGIC = 0x314D5246
FILE_VERSION = 1
INVALID_TEMPERATURE = np.iinfo(np.int16).min


@dataclasses.dataclass(frozen=True)
class RecordingMetadata:
    rows: int
    cols: int
    temperature_scale: int
    frame_rate_hz: float
    frame_record_size: int


@dataclasses.dataclass(frozen=True)
class RecordedFrame:
    sequence: int
    device_millis: int
    temperatures: np.ndarray


class RecordingError(RuntimeError):
    pass


def read_metadata(stream) -> RecordingMetadata:
    raw = stream.read(FILE_HEADER.size)
    if len(raw) != FILE_HEADER.size:
        raise RecordingError("Recording header is missing or truncated")

    magic, version, rows, cols, scale, rate_millihz, record_size, stored_crc = (
        FILE_HEADER.unpack(raw)
    )
    if magic != FILE_MAGIC:
        raise RecordingError("Not a ThermalCare TCIR recording")
    if version != FILE_VERSION:
        raise RecordingError(f"Unsupported TCIR version: {version}")
    if zlib.crc32(raw[:-CRC32.size]) & 0xFFFFFFFF != stored_crc:
        raise RecordingError("Recording header CRC is invalid")

    expected_size = FRAME_HEADER.size + rows * cols * 2 + CRC32.size
    if record_size != expected_size:
        raise RecordingError(
            f"Unexpected frame record size: {record_size} (expected {expected_size})"
        )
    if rows <= 0 or cols <= 0 or scale <= 0:
        raise RecordingError("Recording dimensions or temperature scale are invalid")

    return RecordingMetadata(
        rows=rows,
        cols=cols,
        temperature_scale=scale,
        frame_rate_hz=rate_millihz / 1000.0,
        frame_record_size=record_size,
    )


def iter_recorded_frames(
    path: str | pathlib.Path, *, strict: bool = True
) -> Iterator[RecordedFrame]:
    with pathlib.Path(path).open("rb") as stream:
        metadata = read_metadata(stream)
        pixel_count = metadata.rows * metadata.cols

        while True:
            raw = stream.read(metadata.frame_record_size)
            if not raw:
                return
            if len(raw) != metadata.frame_record_size:
                if strict:
                    raise RecordingError("Last frame is truncated")
                return

            magic, sequence, device_millis = FRAME_HEADER.unpack_from(raw)
            stored_crc = CRC32.unpack_from(raw, len(raw) - CRC32.size)[0]
            if magic != FRAME_MAGIC or zlib.crc32(raw[:-CRC32.size]) & 0xFFFFFFFF != stored_crc:
                if strict:
                    raise RecordingError(f"Frame {sequence} failed CRC validation")
                return

            encoded = np.frombuffer(
                raw,
                dtype="<i2",
                count=pixel_count,
                offset=FRAME_HEADER.size,
            )
            values = encoded.astype(np.float32) / metadata.temperature_scale
            values[encoded == INVALID_TEMPERATURE] = np.nan
            yield RecordedFrame(
                sequence=sequence,
                device_millis=device_millis,
                temperatures=values.reshape(metadata.rows, metadata.cols),
            )


def inspect_recording(
    path: str | pathlib.Path, *, strict: bool = True
) -> tuple[RecordingMetadata, int]:
    path = pathlib.Path(path)
    with path.open("rb") as stream:
        metadata = read_metadata(stream)
    frame_count = sum(1 for _ in iter_recorded_frames(path, strict=strict))
    return metadata, frame_count
