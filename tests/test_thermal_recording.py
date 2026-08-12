import pathlib
import struct
import tempfile
import unittest
import zlib

import numpy as np

from thermal_recording import (
    FILE_HEADER,
    FRAME_HEADER,
    FRAME_MAGIC,
    RecordingError,
    inspect_recording,
    iter_recorded_frames,
)


ROWS = 24
COLS = 32
SCALE = 100
FRAME_RECORD_SIZE = FRAME_HEADER.size + ROWS * COLS * 2 + 4


def recording_bytes(frame_count=2):
    header_without_crc = struct.pack(
        "<4sHHHHII", b"TCIR", 1, ROWS, COLS, SCALE, 4000, FRAME_RECORD_SIZE
    )
    content = bytearray(header_without_crc)
    content.extend(struct.pack("<I", zlib.crc32(header_without_crc) & 0xFFFFFFFF))

    for sequence in range(frame_count):
        frame_header = FRAME_HEADER.pack(FRAME_MAGIC, sequence, sequence * 250)
        temperatures = (
            np.arange(ROWS * COLS, dtype=np.int16) + 2000 + sequence
        ).astype("<i2").tobytes()
        record_without_crc = frame_header + temperatures
        content.extend(record_without_crc)
        content.extend(
            struct.pack("<I", zlib.crc32(record_without_crc) & 0xFFFFFFFF)
        )
    return bytes(content)


class ThermalRecordingTests(unittest.TestCase):
    def write_temp(self, data):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        path = pathlib.Path(directory.name) / "sample.tcir"
        path.write_bytes(data)
        return path

    def test_reads_valid_recording(self):
        path = self.write_temp(recording_bytes())
        metadata, count = inspect_recording(path)
        frames = list(iter_recorded_frames(path))

        self.assertEqual((metadata.rows, metadata.cols), (ROWS, COLS))
        self.assertEqual(metadata.frame_rate_hz, 4.0)
        self.assertEqual(count, 2)
        self.assertEqual(frames[1].sequence, 1)
        self.assertEqual(frames[1].device_millis, 250)
        self.assertAlmostEqual(float(frames[0].temperatures[0, 0]), 20.0)

    def test_rejects_bad_frame_crc(self):
        data = bytearray(recording_bytes(1))
        data[FILE_HEADER.size + FRAME_HEADER.size + 10] ^= 0x01
        path = self.write_temp(data)
        with self.assertRaises(RecordingError):
            list(iter_recorded_frames(path))

    def test_ignores_partial_last_frame_in_recovery_mode(self):
        data = recording_bytes(2)[:-100]
        path = self.write_temp(data)
        frames = list(iter_recorded_frames(path, strict=False))
        self.assertEqual(len(frames), 1)
        _, count = inspect_recording(path, strict=False)
        self.assertEqual(count, 1)


if __name__ == "__main__":
    unittest.main()
