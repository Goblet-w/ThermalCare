#include <Wire.h>
#include <Adafruit_MLX90640.h>

constexpr int SDA_PIN = 19;
constexpr int SCL_PIN = 18;
constexpr uint32_t I2C_FREQUENCY = 400000;
constexpr uint32_t SERIAL_BAUD = 921600;
constexpr size_t PIXEL_COUNT = 32 * 24;

Adafruit_MLX90640 mlx;
float frame[PIXEL_COUNT];

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(200);

  // ESP32 Wire.begin argument order is SDA, SCL, frequency.
  if (!Wire.begin(SDA_PIN, SCL_PIN, I2C_FREQUENCY)) {
    Serial.println("# ERROR: failed to start I2C");
    while (true) {
      delay(1000);
    }
  }

  if (!mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) {
    Serial.println("# ERROR: MLX90640 not found at I2C address 0x33");
    while (true) {
      delay(1000);
    }
  }

  mlx.setMode(MLX90640_CHESS);
  mlx.setResolution(MLX90640_ADC_18BIT);
  mlx.setRefreshRate(MLX90640_4_HZ);

  Serial.println("# MLX90640 ready: 32x24, CSV, degC, 4 Hz");
}

void loop() {
  if (mlx.getFrame(frame) != 0) {
    Serial.println("# ERROR: failed to read frame");
    delay(10);
    return;
  }

  // One complete 32x24 frame per line, in row-major order.
  for (size_t i = 0; i < PIXEL_COUNT; ++i) {
    if (i != 0) {
      Serial.write(',');
    }
    Serial.print(frame[i], 2);
  }
  Serial.write('\n');
}
