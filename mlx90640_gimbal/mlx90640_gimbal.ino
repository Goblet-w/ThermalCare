#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_I2CDevice.h>

// Adafruit exposes only a two-page getFrame(). Page-level access is used here
// so target measurements can be corrected after every MLX90640 subpage.
#define private public
#include <Adafruit_MLX90640.h>
#undef private
#include <esp_system.h>

constexpr int SDA_PIN = 19;
constexpr int SCL_PIN = 18;
constexpr uint32_t I2C_TURBO_FREQUENCY = 1000000;
constexpr uint32_t I2C_FAST_FREQUENCY = 400000;
constexpr uint32_t I2C_MEDIUM_FREQUENCY = 200000;
constexpr uint32_t I2C_SAFE_FREQUENCY = 100000;
constexpr uint32_t SERIAL_BAUD = 921600;

constexpr int PAN_SERVO_PIN = 25;   // D1: horizontal axis
constexpr int TILT_SERVO_PIN = 26;  // D2: vertical axis
constexpr uint32_t SERVO_FREQUENCY = 50;
constexpr uint8_t SERVO_RESOLUTION_BITS = 14;
constexpr uint32_t SERVO_MAX_DUTY = (1UL << SERVO_RESOLUTION_BITS) - 1;
constexpr float SERVO_PERIOD_US = 1000000.0f / SERVO_FREQUENCY;

// Start with conservative limits to avoid driving the gimbal into hard stops.
constexpr float PAN_MIN_US = 1100.0f;
constexpr float PAN_MAX_US = 1900.0f;
constexpr float TILT_MIN_US = 1100.0f;
constexpr float TILT_MAX_US = 1900.0f;
constexpr float SERVO_CENTER_US = 1500.0f;

// Change either sign if that axis moves away from the hot spot.
constexpr float PAN_DIRECTION = 1.0f;
constexpr float TILT_DIRECTION = 1.0f;

constexpr float TARGET_DELTA_C = 1.0f;
constexpr int MIN_TARGET_PIXELS = 3;
constexpr float ASSOCIATION_RADIUS_PIXELS = 4.0f;
constexpr float DEADBAND_PIXELS = 0.6f;
constexpr float FAST_TRACK_ERROR_PIXELS = 6.0f;
constexpr float ALPHA_BETA_ALPHA = 0.68f;
constexpr float ALPHA_BETA_BETA = 0.06f;
constexpr float MAX_TRACKER_VELOCITY_PIXELS_PER_SECOND = 15.0f;
constexpr float PREDICTION_LEAD_SECONDS = 0.06f;
constexpr uint32_t TARGET_TIMEOUT_MS = 350;
constexpr float SWITCH_CANDIDATE_RADIUS_PIXELS = 1.8f;
constexpr uint8_t SWITCH_CONFIRMATION_FRAMES = 4;
constexpr float MIN_PLAUSIBLE_SCENE_MEAN_C = -20.0f;
constexpr float MAX_PLAUSIBLE_SCENE_MEAN_C = 80.0f;
constexpr float MAX_SCENE_MEAN_STEP_C = 20.0f;

constexpr float CONTROL_KP_US_PER_SECOND_PER_PIXEL = 130.0f;
constexpr float VELOCITY_FEEDFORWARD_US_PER_PIXEL = 3.0f;
constexpr float FAST_TRACK_MIN_SPEED_US_PER_SECOND = 2200.0f;
constexpr float MAX_SERVO_SPEED_US_PER_SECOND = 3500.0f;
constexpr float MAX_SERVO_ACCEL_US_PER_SECOND2 = 30000.0f;
constexpr float MAX_SERVO_JERK_US_PER_SECOND3 = 300000.0f;
constexpr uint32_t SERVO_TICK_MS = 10;

constexpr int FRAME_ROWS = 24;
constexpr int FRAME_COLS = 32;
constexpr int PIXEL_COUNT = FRAME_ROWS * FRAME_COLS;
constexpr float THERMAL_EMISSIVITY = 0.95f;

Adafruit_MLX90640 mlx;
float frame[PIXEL_COUNT];
uint16_t rawSubpage[834];
int lastSubpage = -1;
uint8_t visited[PIXEL_COUNT];
uint16_t floodQueue[PIXEL_COUNT];

volatile float panPulseUs = SERVO_CENTER_US;
volatile float tiltPulseUs = SERVO_CENTER_US;
float panVelocityUsPerSecond = 0.0f;
float tiltVelocityUsPerSecond = 0.0f;
float panAccelerationUsPerSecond2 = 0.0f;
float tiltAccelerationUsPerSecond2 = 0.0f;

portMUX_TYPE trackerMux = portMUX_INITIALIZER_UNLOCKED;
volatile bool trackerValid = false;
volatile float trackerX = (FRAME_ROWS - 1) * 0.5f;
volatile float trackerY = (FRAME_COLS - 1) * 0.5f;
volatile float trackerVelocityX = 0.0f;
volatile float trackerVelocityY = 0.0f;
volatile uint32_t trackerUpdatedMs = 0;
uint32_t lastMeasurementUs = 0;

uint32_t lastStatusMs = 0;
uint32_t activeI2CFrequency = I2C_SAFE_FREQUENCY;
uint32_t fpsWindowStartMs = 0;
uint32_t fpsWindowFrames = 0;
float measuredFps = 0.0f;
float lastReadMs = 0.0f;
float averageReadMs = 0.0f;
uint8_t discardFrames = 2;
float switchCandidateX = 0.0f;
float switchCandidateY = 0.0f;
uint8_t switchCandidateCount = 0;
uint32_t rejectedFrameCount = 0;
bool hasValidSceneMean = false;
float lastValidSceneMean = 0.0f;
uint8_t consecutiveReadErrors = 0;

float clampFloat(float value, float lower, float upper) {
  if (value < lower) {
    return lower;
  }
  if (value > upper) {
    return upper;
  }
  return value;
}

void writeServoPulse(int pin, float pulseUs) {
  uint32_t duty = lroundf(pulseUs * SERVO_MAX_DUTY / SERVO_PERIOD_US);
  ledcWrite(pin, duty);
}

float applySoftDeadband(float error) {
  if (fabsf(error) <= DEADBAND_PIXELS) {
    return 0.0f;
  }
  return error > 0.0f ? error - DEADBAND_PIXELS
                      : error + DEADBAND_PIXELS;
}

float calculateTrackingVelocity(float error, float targetVelocity) {
  float command = CONTROL_KP_US_PER_SECOND_PER_PIXEL * error +
                  VELOCITY_FEEDFORWARD_US_PER_PIXEL * targetVelocity;
  if (fabsf(error) >= FAST_TRACK_ERROR_PIXELS &&
      fabsf(command) < FAST_TRACK_MIN_SPEED_US_PER_SECOND) {
    command = copysignf(FAST_TRACK_MIN_SPEED_US_PER_SECOND, error);
  }
  return command;
}

void updateMotionAxis(float desiredVelocity, float dt, float direction,
                      float minimumPulse, float maximumPulse,
                      float &pulse, float &velocity, float &acceleration) {
  desiredVelocity = clampFloat(direction * desiredVelocity,
                               -MAX_SERVO_SPEED_US_PER_SECOND,
                               MAX_SERVO_SPEED_US_PER_SECOND);
  float desiredAcceleration = clampFloat(
      (desiredVelocity - velocity) / dt, -MAX_SERVO_ACCEL_US_PER_SECOND2,
      MAX_SERVO_ACCEL_US_PER_SECOND2);
  const float maxAccelerationChange = MAX_SERVO_JERK_US_PER_SECOND3 * dt;
  acceleration += clampFloat(desiredAcceleration - acceleration,
                             -maxAccelerationChange,
                             maxAccelerationChange);
  acceleration = clampFloat(acceleration, -MAX_SERVO_ACCEL_US_PER_SECOND2,
                            MAX_SERVO_ACCEL_US_PER_SECOND2);
  velocity += acceleration * dt;
  velocity = clampFloat(velocity, -MAX_SERVO_SPEED_US_PER_SECOND,
                        MAX_SERVO_SPEED_US_PER_SECOND);

  float nextPulse = pulse + velocity * dt;
  if (nextPulse <= minimumPulse) {
    nextPulse = minimumPulse;
    if (velocity < 0.0f) {
      velocity = 0.0f;
      acceleration = 0.0f;
    }
  } else if (nextPulse >= maximumPulse) {
    nextPulse = maximumPulse;
    if (velocity > 0.0f) {
      velocity = 0.0f;
      acceleration = 0.0f;
    }
  }
  pulse = nextPulse;
}

void servoInterpolationTask(void *) {
  uint32_t previousStepUs = micros();
  while (true) {
    const uint32_t stepUs = micros();
    const float dt = clampFloat((stepUs - previousStepUs) / 1e6f,
                                0.005f, 0.05f);
    previousStepUs = stepUs;
    float pan = panPulseUs;
    float tilt = tiltPulseUs;
    float predictedX;
    float predictedY;
    float velocityX;
    float velocityY;
    uint32_t updatedMs;
    bool valid;

    portENTER_CRITICAL(&trackerMux);
    predictedX = trackerX;
    predictedY = trackerY;
    velocityX = trackerVelocityX;
    velocityY = trackerVelocityY;
    updatedMs = trackerUpdatedMs;
    valid = trackerValid;
    portEXIT_CRITICAL(&trackerMux);

    valid = valid && millis() - updatedMs <= TARGET_TIMEOUT_MS;
    float panDesiredVelocity = 0.0f;
    float tiltDesiredVelocity = 0.0f;
    if (valid) {
      predictedX += velocityX * PREDICTION_LEAD_SECONDS;
      predictedY += velocityY * PREDICTION_LEAD_SECONDS;
      const float errorX = applySoftDeadband(
          predictedX - (FRAME_ROWS - 1) * 0.5f);
      const float errorY = applySoftDeadband(
          predictedY - (FRAME_COLS - 1) * 0.5f);
      panDesiredVelocity = calculateTrackingVelocity(errorX, velocityX);
      tiltDesiredVelocity = calculateTrackingVelocity(errorY, velocityY);
    }

    updateMotionAxis(panDesiredVelocity, dt, PAN_DIRECTION, PAN_MIN_US,
                     PAN_MAX_US, pan, panVelocityUsPerSecond,
                     panAccelerationUsPerSecond2);
    updateMotionAxis(tiltDesiredVelocity, dt, TILT_DIRECTION, TILT_MIN_US,
                     TILT_MAX_US, tilt, tiltVelocityUsPerSecond,
                     tiltAccelerationUsPerSecond2);

    if (fabsf(pan - panPulseUs) >= 0.5f) {
      panPulseUs = pan;
      writeServoPulse(PAN_SERVO_PIN, pan);
    }
    if (fabsf(tilt - tiltPulseUs) >= 0.5f) {
      tiltPulseUs = tilt;
      writeServoPulse(TILT_SERVO_PIN, tilt);
    }
    // Always block so IDLE0 can run and service the task watchdog. An
    // absolute-period delay can spin while catching up after a missed tick.
    vTaskDelay(pdMS_TO_TICKS(SERVO_TICK_MS));
  }
}

bool getPredictedTarget(float &predictedX, float &predictedY) {
  float velocityX;
  float velocityY;
  uint32_t updatedMs;
  bool valid;
  portENTER_CRITICAL(&trackerMux);
  predictedX = trackerX;
  predictedY = trackerY;
  velocityX = trackerVelocityX;
  velocityY = trackerVelocityY;
  updatedMs = trackerUpdatedMs;
  valid = trackerValid;
  portEXIT_CRITICAL(&trackerMux);
  if (!valid || millis() - updatedMs > TARGET_TIMEOUT_MS) {
    return false;
  }
  const float elapsed = (millis() - updatedMs) / 1000.0f;
  predictedX += velocityX * elapsed;
  predictedY += velocityY * elapsed;
  return true;
}

bool isCurrentSubpagePixel(int index) {
  const int row = index / FRAME_COLS;
  const int col = index % FRAME_COLS;
  return ((row + col) & 1) == lastSubpage;
}

bool locateHotTarget(float &targetPanAxis, float &targetTiltAxis,
                     float &maximumTemp, float &sceneMean,
                     bool &targetAssociated) {
  sceneMean = 0.0f;
  maximumTemp = -1000.0f;
  int validPixelCount = 0;

  for (int i = 0; i < PIXEL_COUNT; ++i) {
    if (!isCurrentSubpagePixel(i)) {
      continue;
    }
    float temperature = frame[i];
    if (!isfinite(temperature) || temperature < -40.0f ||
        temperature > 300.0f) {
      continue;
    }
    sceneMean += temperature;
    ++validPixelCount;
    if (temperature > maximumTemp) {
      maximumTemp = temperature;
    }
  }

  if (validPixelCount == 0) {
    return false;
  }
  sceneMean /= validPixelCount;

  if (maximumTemp < sceneMean + TARGET_DELTA_C) {
    return false;
  }
  const float threshold = sceneMean + TARGET_DELTA_C;
  memset(visited, 0, sizeof(visited));

  float predictedX = 0.0f;
  float predictedY = 0.0f;
  const bool predictorAvailable = getPredictedTarget(predictedX, predictedY);
  bool bestFound = false;
  bool bestAssociated = false;
  float bestMetric = -1000000.0f;

  for (int start = 0; start < PIXEL_COUNT; ++start) {
    if (!isCurrentSubpagePixel(start) || visited[start] ||
        !isfinite(frame[start]) || frame[start] <= threshold) {
      continue;
    }

    int head = 0;
    int tail = 0;
    floodQueue[tail++] = start;
    visited[start] = 1;
    int area = 0;
    float totalWeight = 0.0f;
    float weightedX = 0.0f;
    float weightedY = 0.0f;
    float componentPeak = -1000.0f;

    while (head < tail) {
      const int index = floodQueue[head++];
      const int row = index / FRAME_COLS;
      const int col = index % FRAME_COLS;
      const float excess = frame[index] - threshold;
      const float weight = excess * excess;
      ++area;
      totalWeight += weight;
      weightedX += col * weight;
      weightedY += row * weight;
      componentPeak = fmaxf(componentPeak, frame[index]);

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
          if (isCurrentSubpagePixel(nextIndex) && !visited[nextIndex] &&
              isfinite(frame[nextIndex]) && frame[nextIndex] > threshold) {
            visited[nextIndex] = 1;
            floodQueue[tail++] = nextIndex;
          }
        }
      }
    }

    if (area < MIN_TARGET_PIXELS || totalWeight <= 0.0f) {
      continue;
    }
    const float rawX = weightedX / totalWeight;
    const float rawY = weightedY / totalWeight;
    const float panAxis = rawY;
    const float tiltAxis = (FRAME_COLS - 1) - rawX;
    const float deltaX = panAxis - predictedX;
    const float deltaY = tiltAxis - predictedY;
    const float distanceSquared = deltaX * deltaX + deltaY * deltaY;
    const bool associated = predictorAvailable &&
                            distanceSquared <= ASSOCIATION_RADIUS_PIXELS *
                                                   ASSOCIATION_RADIUS_PIXELS;
    // Prefer the nearest associated region. During reacquisition, prefer the
    // hottest region and use area only as a small tie breaker.
    const float metric = associated
                             ? -distanceSquared
                             : componentPeak + fminf(area, 20) * 0.02f;
    if (!bestFound || (associated && !bestAssociated) ||
        (associated == bestAssociated && metric > bestMetric)) {
      bestFound = true;
      bestAssociated = associated;
      bestMetric = metric;
      targetPanAxis = panAxis;
      targetTiltAxis = tiltAxis;
      targetAssociated = associated;
    }
  }
  return bestFound;
}

bool frameIsPlausible(float sceneMean, float maximumTemp) {
  if (!isfinite(sceneMean) || !isfinite(maximumTemp) ||
      sceneMean < MIN_PLAUSIBLE_SCENE_MEAN_C ||
      sceneMean > MAX_PLAUSIBLE_SCENE_MEAN_C || maximumTemp < sceneMean) {
    return false;
  }
  return !hasValidSceneMean ||
         fabsf(sceneMean - lastValidSceneMean) <= MAX_SCENE_MEAN_STEP_C;
}

bool updateTracker(float measuredX, float measuredY,
                   bool measurementAssociated) {
  const uint32_t nowUs = micros();
  float dt = lastMeasurementUs == 0 ? 0.1f : (nowUs - lastMeasurementUs) / 1e6f;
  lastMeasurementUs = nowUs;
  dt = clampFloat(dt, 0.01f, 0.5f);

  portENTER_CRITICAL(&trackerMux);
  const bool trackerIsFresh =
      trackerValid && millis() - trackerUpdatedMs <= TARGET_TIMEOUT_MS;
  if (!trackerIsFresh) {
    trackerX = measuredX;
    trackerY = measuredY;
    trackerVelocityX = 0.0f;
    trackerVelocityY = 0.0f;
    trackerValid = true;
  } else {
    const float predictedX = trackerX + trackerVelocityX * dt;
    const float predictedY = trackerY + trackerVelocityY * dt;
    const float residualX = measuredX - predictedX;
    const float residualY = measuredY - predictedY;
    if (!measurementAssociated) {
      const float candidateDeltaX = measuredX - switchCandidateX;
      const float candidateDeltaY = measuredY - switchCandidateY;
      const bool sameCandidate =
          switchCandidateCount > 0 &&
          candidateDeltaX * candidateDeltaX + candidateDeltaY * candidateDeltaY <=
              SWITCH_CANDIDATE_RADIUS_PIXELS *
                  SWITCH_CANDIDATE_RADIUS_PIXELS;
      if (sameCandidate) {
        ++switchCandidateCount;
      } else {
        switchCandidateX = measuredX;
        switchCandidateY = measuredY;
        switchCandidateCount = 1;
      }

      if (switchCandidateCount < SWITCH_CONFIRMATION_FRAMES) {
        portEXIT_CRITICAL(&trackerMux);
        return false;
      }

      trackerX = measuredX;
      trackerY = measuredY;
      trackerVelocityX = 0.0f;
      trackerVelocityY = 0.0f;
      switchCandidateCount = 0;
      trackerUpdatedMs = millis();
      portEXIT_CRITICAL(&trackerMux);
      return true;
    }

    switchCandidateCount = 0;
    trackerX = predictedX + ALPHA_BETA_ALPHA * residualX;
    trackerY = predictedY + ALPHA_BETA_ALPHA * residualY;
    trackerVelocityX += ALPHA_BETA_BETA / dt * residualX;
    trackerVelocityY += ALPHA_BETA_BETA / dt * residualY;
    trackerVelocityX = clampFloat(
        trackerVelocityX, -MAX_TRACKER_VELOCITY_PIXELS_PER_SECOND,
        MAX_TRACKER_VELOCITY_PIXELS_PER_SECOND);
    trackerVelocityY = clampFloat(
        trackerVelocityY, -MAX_TRACKER_VELOCITY_PIXELS_PER_SECOND,
        MAX_TRACKER_VELOCITY_PIXELS_PER_SECOND);
  }
  switchCandidateCount = 0;
  trackerUpdatedMs = millis();
  portEXIT_CRITICAL(&trackerMux);
  return true;
}

int readThermalSubpage() {
  const int subpage = mlx.MLX90640_GetFrameData(0, rawSubpage);
  if (subpage < 0) {
    return subpage;
  }
  const float ambient = mlx.MLX90640_GetTa(rawSubpage, &mlx._params);
  mlx.MLX90640_CalculateTo(rawSubpage, &mlx._params, THERMAL_EMISSIVITY,
                           ambient - OPENAIR_TA_SHIFT, frame);
  lastSubpage = subpage;
  return subpage;
}

void stopWithError(const char *message) {
  while (true) {
    Serial.println(message);
    delay(1000);
  }
}

void recoverI2cBus() {
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(SCL_PIN, HIGH);
  delayMicroseconds(10);

  for (int pulse = 0; pulse < 9 && digitalRead(SDA_PIN) == LOW; ++pulse) {
    digitalWrite(SCL_PIN, LOW);
    delayMicroseconds(10);
    digitalWrite(SCL_PIN, HIGH);
    delayMicroseconds(10);
  }

  pinMode(SDA_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(SDA_PIN, LOW);
  delayMicroseconds(10);
  digitalWrite(SCL_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(SDA_PIN, HIGH);
  delayMicroseconds(10);
  pinMode(SDA_PIN, INPUT_PULLUP);
  pinMode(SCL_PIN, INPUT_PULLUP);
}

bool initializeThermalSensor() {
  constexpr uint32_t frequencies[] = {I2C_TURBO_FREQUENCY,
                                      I2C_FAST_FREQUENCY,
                                      I2C_MEDIUM_FREQUENCY,
                                      I2C_SAFE_FREQUENCY};
  constexpr int attemptsPerFrequency = 2;

  for (uint32_t frequency : frequencies) {
    for (int attempt = 1; attempt <= attemptsPerFrequency; ++attempt) {
      recoverI2cBus();
      Wire.end();
      Wire.setBufferSize(1024);
      if (Wire.begin(SDA_PIN, SCL_PIN, frequency)) {
        Wire.setTimeOut(200);
        if (mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) {
          activeI2CFrequency = frequency;
          return true;
        }
      }

      Serial.printf("# INIT: MLX90640 retry %d/%d at %lu Hz\n", attempt,
                    attemptsPerFrequency, frequency);
      Wire.end();
      delay(300);
    }
  }
  return false;
}

void configureSensorForBusSpeed() {
  mlx.setMode(MLX90640_CHESS);
  mlx.setResolution(MLX90640_ADC_16BIT);
  // The current Adafruit transfer takes slightly longer than a 32 Hz page
  // interval, so 16 pages/s is the fastest stable full-frame configuration.
  mlx.setRefreshRate(activeI2CFrequency >= I2C_TURBO_FREQUENCY
                         ? MLX90640_16_HZ
                         : MLX90640_4_HZ);
}

void invalidateTracker() {
  portENTER_CRITICAL(&trackerMux);
  trackerValid = false;
  trackerVelocityX = 0.0f;
  trackerVelocityY = 0.0f;
  portEXIT_CRITICAL(&trackerMux);
  switchCandidateCount = 0;
  lastMeasurementUs = 0;
}

bool recoverThermalSensor() {
  Serial.printf("# RECOVERY: restarting MLX90640 after %u read errors\n",
                consecutiveReadErrors);
  invalidateTracker();
  if (!initializeThermalSensor()) {
    Serial.println("# ERROR: MLX90640 recovery failed");
    return false;
  }
  configureSensorForBusSpeed();
  discardFrames = 2;
  hasValidSceneMean = false;
  consecutiveReadErrors = 0;
  Serial.printf("# RECOVERY: MLX90640 ready, I2C=%lu Hz\n",
                activeI2CFrequency);
  return true;
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(200);
  Serial.printf("# RESET: esp_reason=%d\n", static_cast<int>(esp_reset_reason()));

  for (float &temperature : frame) {
    temperature = NAN;
  }

  Serial.println("# INIT: reading MLX90640 calibration data");
  if (!initializeThermalSensor()) {
    stopWithError("# ERROR: failed to initialize MLX90640");
  }
  Serial.println("# INIT: MLX90640 calibration ready");

  configureSensorForBusSpeed();

  if (!ledcAttach(PAN_SERVO_PIN, SERVO_FREQUENCY, SERVO_RESOLUTION_BITS) ||
      !ledcAttach(TILT_SERVO_PIN, SERVO_FREQUENCY, SERVO_RESOLUTION_BITS)) {
    stopWithError("# ERROR: failed to initialize servo PWM");
  }

  writeServoPulse(PAN_SERVO_PIN, SERVO_CENTER_US);
  writeServoPulse(TILT_SERVO_PIN, SERVO_CENTER_US);
  panPulseUs = SERVO_CENTER_US;
  tiltPulseUs = SERVO_CENTER_US;

  if (xTaskCreatePinnedToCore(servoInterpolationTask, "servo_control", 4096,
                              nullptr, 1, nullptr, 0) != pdPASS) {
    stopWithError("# ERROR: failed to start servo control task");
  }
  delay(800);
  fpsWindowStartMs = millis();

  Serial.printf("# MLX90640 gimbal tracking ready, I2C=%lu Hz\n",
                activeI2CFrequency);
}

void loop() {
  const uint32_t readStartedUs = micros();
  const int subpage = readThermalSubpage();
  if (subpage < 0) {
    ++consecutiveReadErrors;
    if (consecutiveReadErrors >= 3 && !recoverThermalSensor()) {
      delay(500);
    } else {
      delay(1);
    }
    return;
  }
  consecutiveReadErrors = 0;
  lastReadMs = (micros() - readStartedUs) / 1000.0f;
  averageReadMs = averageReadMs == 0.0f
                      ? lastReadMs
                      : averageReadMs * 0.9f + lastReadMs * 0.1f;
  ++fpsWindowFrames;
  const uint32_t fpsElapsedMs = millis() - fpsWindowStartMs;
  if (fpsElapsedMs >= 1000) {
    measuredFps = fpsWindowFrames * 1000.0f / fpsElapsedMs;
    fpsWindowFrames = 0;
    fpsWindowStartMs = millis();
  }

  float targetPanAxis = 0.0f;
  float targetTiltAxis = 0.0f;
  float maximumTemp = 0.0f;
  float sceneMean = 0.0f;
  bool targetAssociated = false;
  bool targetFound = locateHotTarget(targetPanAxis, targetTiltAxis,
                                     maximumTemp, sceneMean,
                                     targetAssociated);
  bool frameValid = frameIsPlausible(sceneMean, maximumTemp);
  bool targetAccepted = false;

  if (discardFrames > 0) {
    --discardFrames;
    frameValid = false;
  }
  if (!frameValid) {
    ++rejectedFrameCount;
  } else {
    lastValidSceneMean = sceneMean;
    hasValidSceneMean = true;
    if (targetFound) {
      targetAccepted = updateTracker(targetPanAxis, targetTiltAxis,
                                     targetAssociated);
    }
  }

  if (millis() - lastStatusMs >= 1000) {
    lastStatusMs = millis();
    Serial.printf("# CTRL page=%d valid=%d found=%d associated=%d accepted=%d "
                  "pan_px=%.2f tilt_px=%.2f "
                  "mean=%.2f max=%.2f "
                  "delta=%.2f update_hz=%.1f page_ms=%.1f i2c=%lu "
                  "rejected=%lu pan_us=%.0f tilt_us=%.0f "
                  "pan_limit=%d tilt_limit=%d\n",
                  lastSubpage, frameValid, targetFound, targetAssociated,
                  targetAccepted, targetPanAxis, targetTiltAxis,
                  sceneMean, maximumTemp,
                  maximumTemp - sceneMean, measuredFps, averageReadMs,
                  activeI2CFrequency, rejectedFrameCount,
                  panPulseUs, tiltPulseUs,
                  panPulseUs <= PAN_MIN_US + 1.0f ||
                      panPulseUs >= PAN_MAX_US - 1.0f,
                  tiltPulseUs <= TILT_MIN_US + 1.0f ||
                      tiltPulseUs >= TILT_MAX_US - 1.0f);
  }
  delay(1);  // Allow the ESP32 idle task to service the task watchdog.
}
