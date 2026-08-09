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

- `mlx90640_gimbal`: Main thermal tracking and gimbal controller.
- `mlx90640_csv`: Streams complete thermal frames for the desktop viewer.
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
