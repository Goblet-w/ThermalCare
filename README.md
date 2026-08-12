# ThermalCare

ESP32-based thermal target tracking with an MLX90640 sensor and a two-axis
MG90S servo gimbal.

## Hardware

- ESP32
- MLX90640 thermal sensor
- Two MG90S servos
- Separate regulated 5 V servo supply with common ground

Default pin assignment:

| Signal | ESP32 pin |
| --- | ---: |
| MLX90640 SDA | GPIO 19 |
| MLX90640 SCL | GPIO 18 |
| Pan servo PWM | GPIO 25 |
| Tilt servo PWM | GPIO 26 |

Do not power both servos from the ESP32 5 V pin. Power the servos from the
external 5 V supply and connect its ground to ESP32 GND.

## Sketches

- `mlx90640_gimbal`: Main tracking controller with background Flash recording.
- `mlx90640_csv`: Streams complete thermal frames for the desktop viewer.
- `mlx90640_flash_recorder`: Saves timestamped thermal frames to ESP32 Flash.
- `thermal_bus_diagnostic`: Tests MLX90640 I2C speed and frame stability.
- `manual_debug`: Interactive sensor and servo diagnostics.
- `servo_speed_test`: Standalone servo motion test.
- `hardware_diagnostic`: Basic wiring and hardware test.
- `mlx90640_subpage_tracker`: Experimental page-level thermal tracker.

## Arduino dependencies

- ESP32 Arduino core
- Adafruit MLX90640
- Adafruit BusIO

Compile and upload the main firmware with Arduino CLI:

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32 mlx90640_gimbal
arduino-cli upload -p COM6 --fqbn esp32:esp32:esp32 mlx90640_gimbal
```

Adjust the serial port and servo direction/limit constants for the installed
hardware.

## Thermal viewer

Install the desktop dependencies:

```powershell
python -m pip install -r requirements.txt
```

Flash `mlx90640_csv` before using the viewer because the real-time gimbal
firmware intentionally does not stream complete CSV frames.

```powershell
python thermal_viewer.py --port COM6 --baud 921600
```

## Mobile recording to ESP32 Flash

The main `mlx90640_gimbal` firmware now tracks the target and automatically
records complete thermal frames in the background at up to 2 FPS. Flash writes
run in a low-priority task and never block the tracking loop waiting for queue
space. Its `# CTRL` line reports `recording`, `recorded`, and `drop` counters.

Use `mlx90640_flash_recorder` when the servos are disconnected and recording
at about 4 FPS is more important than live gimbal tracking. Both sketches use
the same TCIR file format and serial commands described below.

The main firmware defaults to `STABILITY_FIRST_MODE`. It uses every subpage for
responsive control, confirms a target across three consistent measurements,
disables motion prediction, and uses conservative servo speed and acceleration.
For roughly the first two seconds after startup it learns a per-pixel thermal
background while holding the servos at center. Tracking then requires a
connected region that is warmer than the drift-compensated background; keep
hands and other intended targets out of view during this calibration period.
Fresh adjacent subpage pairs are still required for complete-frame display and
recording. Send `v` over the serial port to stream complete CSV frames at about
2 FPS (`x` stops streaming), or launch the viewer with `--manual-stream`. In
this mode, Flash recording is limited to about 1 FPS and only captures after
the servos have settled.

`mlx90640_flash_recorder` automatically creates a new `.tcir` recording every
time the ESP32 starts. It does not overwrite previous sessions. The default 4
MB partition provides about 1.5 MB of LittleFS storage, enough for roughly four
minutes at four complete frames per second.

Compile and upload the recorder firmware:

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32 mlx90640_flash_recorder
arduino-cli upload -p COM6 --fqbn esp32:esp32:esp32 mlx90640_flash_recorder
```

After uploading, disconnect the computer and power the ESP32 from the power
bank. Recording starts automatically. When capture is finished, reconnect the
ESP32 and download the files:

```powershell
python thermal_flash_tool.py --port COM6 status
python thermal_flash_tool.py --port COM6 list
python thermal_flash_tool.py --port COM6 download --all
```

Play a downloaded recording at its original timing or at a different speed:

```powershell
python thermal_viewer.py --file recordings/thermal_000001.tcir
python thermal_viewer.py --file recordings/thermal_000001.tcir --speed 2
```

Convert a recording to standard CSV for another application:

```powershell
python thermal_flash_tool.py convert recordings/thermal_000001.tcir
```

The TCIR file stores temperatures as signed 16-bit centi-degrees. Every frame
contains a sequence number, the ESP32 millisecond timestamp, and CRC32. A
partial final frame caused by power loss is ignored during playback.
