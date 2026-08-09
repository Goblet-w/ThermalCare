#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MLX90640.h>

constexpr int SDA_PIN = 19;
constexpr int SCL_PIN = 18;
constexpr uint8_t SENSOR_ADDRESS = 0x33;
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr uint32_t BUS_SPEEDS[] = {100000, 200000, 400000, 1000000};
constexpr size_t BUS_SPEED_COUNT = sizeof(BUS_SPEEDS) / sizeof(BUS_SPEEDS[0]);
constexpr int PIXEL_COUNT = 32 * 24;

Adafruit_MLX90640 mlx;
float frame[PIXEL_COUNT];

bool addressResponds(uint32_t speed, int attempts, int &successes) {
  Wire.end();
  delay(50);
  if (!Wire.begin(SDA_PIN, SCL_PIN, speed)) {
    successes = 0;
    return false;
  }

  successes = 0;
  for (int i = 0; i < attempts; ++i) {
    Wire.beginTransmission(SENSOR_ADDRESS);
    if (Wire.endTransmission() == 0) {
      ++successes;
    }
    delay(10);
  }
  return successes == attempts;
}

bool beginSensor(uint32_t speed, mlx90640_refreshrate_t refreshRate) {
  Wire.end();
  delay(100);
  if (!Wire.begin(SDA_PIN, SCL_PIN, speed)) {
    return false;
  }
  Wire.setTimeOut(2000);
  if (!mlx.begin(SENSOR_ADDRESS, &Wire)) {
    return false;
  }
  mlx.setMode(MLX90640_CHESS);
  mlx.setResolution(MLX90640_ADC_16BIT);
  mlx.setRefreshRate(refreshRate);
  delay(100);
  return true;
}

bool validateFrame(float &mean, float &minimum, float &maximum) {
  mean = 0.0f;
  minimum = 1000.0f;
  maximum = -1000.0f;
  int finiteCount = 0;
  for (float temperature : frame) {
    if (!isfinite(temperature)) {
      continue;
    }
    mean += temperature;
    minimum = min(minimum, temperature);
    maximum = max(maximum, temperature);
    ++finiteCount;
  }
  if (finiteCount != PIXEL_COUNT) {
    return false;
  }
  mean /= finiteCount;
  return mean >= -20.0f && mean <= 80.0f && minimum >= -100.0f &&
         maximum <= 300.0f;
}

void testFrames(uint32_t speed, mlx90640_refreshrate_t refreshRate,
                const char *rateLabel, int frameCount) {
  Serial.printf("# FRAME_TEST speed=%lu refresh=%s begin\n", speed, rateLabel);
  if (!beginSensor(speed, refreshRate)) {
    Serial.printf("# FRAME_RESULT speed=%lu refresh=%s init=FAIL\n", speed,
                  rateLabel);
    return;
  }

  int readErrors = 0;
  int invalidFrames = 0;
  uint64_t totalReadUs = 0;
  float lastMean = NAN;
  float lastMaximum = NAN;
  for (int i = 0; i < frameCount; ++i) {
    const uint32_t startedUs = micros();
    const int status = mlx.getFrame(frame);
    const uint32_t elapsedUs = micros() - startedUs;
    totalReadUs += elapsedUs;
    if (status != 0) {
      ++readErrors;
      Serial.printf("# FRAME speed=%lu refresh=%s index=%d status=%d ms=%.1f\n",
                    speed, rateLabel, i, status, elapsedUs / 1000.0f);
      continue;
    }

    float minimum;
    bool valid = validateFrame(lastMean, minimum, lastMaximum);
    if (!valid) {
      ++invalidFrames;
    }
    Serial.printf("# FRAME speed=%lu refresh=%s index=%d valid=%d ms=%.1f "
                  "mean=%.2f min=%.2f max=%.2f\n",
                  speed, rateLabel, i, valid, elapsedUs / 1000.0f, lastMean,
                  minimum, lastMaximum);
  }

  const float averageMs = totalReadUs / (1000.0f * frameCount);
  Serial.printf("# FRAME_RESULT speed=%lu refresh=%s init=OK read_errors=%d "
                "invalid=%d avg_ms=%.1f estimated_fps=%.2f\n",
                speed, rateLabel, readErrors, invalidFrames, averageMs,
                averageMs > 0.0f ? 1000.0f / averageMs : 0.0f);
}

void stressTest(uint32_t speed, int frameCount) {
  Serial.printf("# STRESS_TEST speed=%lu frames=%d begin\n", speed, frameCount);
  if (!beginSensor(speed, MLX90640_32_HZ)) {
    Serial.println("# STRESS_RESULT init=FAIL");
    return;
  }

  int readErrors = 0;
  int invalidFrames = 0;
  uint64_t totalReadUs = 0;
  uint32_t minimumReadUs = UINT32_MAX;
  uint32_t maximumReadUs = 0;
  for (int i = 0; i < frameCount; ++i) {
    const uint32_t startedUs = micros();
    const int status = mlx.getFrame(frame);
    const uint32_t elapsedUs = micros() - startedUs;
    totalReadUs += elapsedUs;
    minimumReadUs = min(minimumReadUs, elapsedUs);
    maximumReadUs = max(maximumReadUs, elapsedUs);

    float mean;
    float minimum;
    float maximum;
    if (status != 0) {
      ++readErrors;
    } else if (!validateFrame(mean, minimum, maximum)) {
      ++invalidFrames;
    }

    if ((i + 1) % 50 == 0) {
      Serial.printf("# STRESS_PROGRESS frames=%d read_errors=%d invalid=%d\n",
                    i + 1, readErrors, invalidFrames);
    }
  }

  const float averageMs = totalReadUs / (1000.0f * frameCount);
  Serial.printf("# STRESS_RESULT init=OK frames=%d read_errors=%d invalid=%d "
                "avg_ms=%.2f min_ms=%.2f max_ms=%.2f fps=%.2f\n",
                frameCount, readErrors, invalidFrames, averageMs,
                minimumReadUs / 1000.0f, maximumReadUs / 1000.0f,
                1000.0f / averageMs);
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(500);
  Serial.println("# THERMAL_BUS_DIAGNOSTIC_BEGIN");
  Serial.printf("# pins SDA=%d SCL=%d address=0x%02X\n", SDA_PIN, SCL_PIN,
                SENSOR_ADDRESS);

  for (size_t i = 0; i < BUS_SPEED_COUNT; ++i) {
    int successes = 0;
    addressResponds(BUS_SPEEDS[i], 10, successes);
    Serial.printf("# ACK_TEST speed=%lu success=%d/10\n", BUS_SPEEDS[i],
                  successes);
  }

  stressTest(1000000, 300);

  Wire.end();
  Serial.println("# THERMAL_BUS_DIAGNOSTIC_DONE");
}

void loop() {
  delay(1000);
}
