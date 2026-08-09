#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_I2CDevice.h>

// Experimental access to the Melexis page-level functions wrapped privately
// by Adafruit_MLX90640. This sketch is kept separate from production firmware.
#define private public
#include <Adafruit_MLX90640.h>
#undef private

constexpr int SDA_PIN = 19;
constexpr int SCL_PIN = 18;
constexpr uint32_t I2C_FREQUENCY = 1000000;
constexpr uint32_t SERIAL_BAUD = 921600;
constexpr int FRAME_ROWS = 24;
constexpr int FRAME_COLS = 32;
constexpr int PIXEL_COUNT = FRAME_ROWS * FRAME_COLS;
constexpr float EMISSIVITY = 0.95f;
constexpr float TARGET_DELTA_C = 1.0f;
constexpr int MIN_TARGET_PIXELS = 3;
constexpr float ASSOCIATION_RADIUS_PIXELS = 7.0f;

Adafruit_MLX90640 mlx;
uint16_t rawPage[834];
float thermalFrame[PIXEL_COUNT];
uint8_t visited[PIXEL_COUNT];
uint16_t floodQueue[PIXEL_COUNT];
uint8_t receivedPageMask = 0;
uint32_t updateCount = 0;
uint32_t errorCount = 0;
uint32_t invalidCount = 0;
uint32_t rateWindowStartedMs = 0;
uint32_t rateWindowUpdates = 0;
float measuredUpdateHz = 0.0f;
float previousTargetX = NAN;
float previousTargetY = NAN;
bool associatedTargetValid = false;

bool locateTarget(float &targetX, float &targetY, float &sceneMean,
                  float &maximumTemp, int &hotPixelCount) {
  sceneMean = 0.0f;
  maximumTemp = -1000.0f;
  int maximumIndex = -1;
  int finiteCount = 0;
  for (int i = 0; i < PIXEL_COUNT; ++i) {
    const float temperature = thermalFrame[i];
    if (!isfinite(temperature)) {
      continue;
    }
    sceneMean += temperature;
    ++finiteCount;
    if (temperature > maximumTemp) {
      maximumTemp = temperature;
      maximumIndex = i;
    }
  }
  if (finiteCount != PIXEL_COUNT || maximumIndex < 0) {
    return false;
  }
  sceneMean /= finiteCount;
  if (sceneMean < -20.0f || sceneMean > 80.0f || maximumTemp > 300.0f ||
      maximumTemp - sceneMean < TARGET_DELTA_C) {
    return false;
  }

  const float threshold = sceneMean + TARGET_DELTA_C;
  memset(visited, 0, sizeof(visited));
  bool bestFound = false;
  bool bestAssociated = false;
  float bestMetric = -1.0f;

  for (int seed = 0; seed < PIXEL_COUNT; ++seed) {
    if (visited[seed] || !isfinite(thermalFrame[seed]) ||
        thermalFrame[seed] <= threshold) {
      continue;
    }

    int head = 0;
    int tail = 0;
    int area = 0;
    float totalWeight = 0.0f;
    float weightedX = 0.0f;
    float weightedY = 0.0f;
    visited[seed] = 1;
    floodQueue[tail++] = seed;

    while (head < tail) {
      const int index = floodQueue[head++];
      const int row = index / FRAME_COLS;
      const int col = index % FRAME_COLS;
      const float excess = thermalFrame[index] - threshold;
      const float weight = excess * excess;
      totalWeight += weight;
      weightedX += col * weight;
      weightedY += row * weight;
      ++area;

      for (int rowOffset = -1; rowOffset <= 1; ++rowOffset) {
        for (int colOffset = -1; colOffset <= 1; ++colOffset) {
          if (rowOffset == 0 && colOffset == 0) {
            continue;
          }
          const int nextRow = row + rowOffset;
          const int nextCol = col + colOffset;
          if (nextRow < 0 || nextRow >= FRAME_ROWS || nextCol < 0 ||
              nextCol >= FRAME_COLS) {
            continue;
          }
          const int nextIndex = nextRow * FRAME_COLS + nextCol;
          if (!visited[nextIndex] && isfinite(thermalFrame[nextIndex]) &&
              thermalFrame[nextIndex] > threshold) {
            visited[nextIndex] = 1;
            floodQueue[tail++] = nextIndex;
          }
        }
      }
    }

    if (area < MIN_TARGET_PIXELS || totalWeight <= 0.0f) {
      continue;
    }
    const float componentX = weightedX / totalWeight;
    const float componentY = weightedY / totalWeight;
    const float deltaX = componentX - previousTargetX;
    const float deltaY = componentY - previousTargetY;
    const float distanceSquared = deltaX * deltaX + deltaY * deltaY;
    const bool associated =
        associatedTargetValid &&
        distanceSquared <= ASSOCIATION_RADIUS_PIXELS *
                               ASSOCIATION_RADIUS_PIXELS;
    const float metric = associated ? totalWeight - distanceSquared * 0.25f
                                    : totalWeight;
    if (!bestFound || (associated && !bestAssociated) ||
        (associated == bestAssociated && metric > bestMetric)) {
      bestFound = true;
      bestAssociated = associated;
      bestMetric = metric;
      targetX = componentX;
      targetY = componentY;
      hotPixelCount = area;
    }
  }
  return bestFound;
}

void stopWithError(const char *message) {
  Serial.println(message);
  while (true) {
    delay(1000);
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);
  Serial.println("# SUBPAGE_TRACKER_BEGIN");
  Serial.printf("# pins SDA=%d SCL=%d i2c=%lu\n", SDA_PIN, SCL_PIN,
                I2C_FREQUENCY);

  for (float &temperature : thermalFrame) {
    temperature = NAN;
  }

  Wire.setBufferSize(1024);
  if (!Wire.begin(SDA_PIN, SCL_PIN, I2C_FREQUENCY)) {
    stopWithError("# ERROR Wire.begin failed");
  }
  Wire.setTimeOut(2000);
  if (!mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) {
    stopWithError("# ERROR MLX90640 begin failed");
  }
  mlx.setMode(MLX90640_CHESS);
  mlx.setResolution(MLX90640_ADC_16BIT);
  mlx.setRefreshRate(MLX90640_16_HZ);
  delay(100);
  rateWindowStartedMs = millis();
  Serial.println("# SUBPAGE_TRACKER_READY");
}

void loop() {
  const uint32_t startedUs = micros();
  const int page = mlx.MLX90640_GetFrameData(0, rawPage);
  const uint32_t readUs = micros() - startedUs;
  if (page < 0) {
    ++errorCount;
    Serial.printf("# READ_ERROR status=%d errors=%lu read_ms=%.2f\n", page,
                  errorCount, readUs / 1000.0f);
    return;
  }

  const float ambient = mlx.MLX90640_GetTa(rawPage, &mlx._params);
  mlx.MLX90640_CalculateTo(rawPage, &mlx._params, EMISSIVITY,
                           ambient - OPENAIR_TA_SHIFT, thermalFrame);
  receivedPageMask |= 1U << page;
  ++updateCount;
  ++rateWindowUpdates;

  const uint32_t nowMs = millis();
  const uint32_t rateElapsedMs = nowMs - rateWindowStartedMs;
  if (rateElapsedMs >= 1000) {
    measuredUpdateHz = rateWindowUpdates * 1000.0f / rateElapsedMs;
    rateWindowUpdates = 0;
    rateWindowStartedMs = nowMs;
  }

  if (receivedPageMask != 0x03) {
    Serial.printf("# WARMUP page=%d mask=%u read_ms=%.2f\n", page,
                  receivedPageMask, readUs / 1000.0f);
    return;
  }

  float targetX;
  float targetY;
  float sceneMean;
  float maximumTemp;
  int hotPixelCount;
  if (!locateTarget(targetX, targetY, sceneMean, maximumTemp, hotPixelCount)) {
    ++invalidCount;
    Serial.printf("# TARGET_INVALID ts_ms=%lu page=%d invalid=%lu errors=%lu\n",
                  nowMs, page, invalidCount, errorCount);
    return;
  }

  float movement = 0.0f;
  if (isfinite(previousTargetX) && isfinite(previousTargetY)) {
    movement = hypotf(targetX - previousTargetX, targetY - previousTargetY);
  }
  previousTargetX = targetX;
  previousTargetY = targetY;
  associatedTargetValid = true;

  Serial.printf("# TARGET ts_ms=%lu page=%d x=%.3f y=%.3f move=%.3f "
                "mean=%.2f max=%.2f hot=%d read_ms=%.2f hz=%.2f "
                "errors=%lu invalid=%lu\n",
                nowMs, page, targetX, targetY, movement, sceneMean,
                maximumTemp, hotPixelCount, readUs / 1000.0f,
                measuredUpdateHz, errorCount, invalidCount);
}
