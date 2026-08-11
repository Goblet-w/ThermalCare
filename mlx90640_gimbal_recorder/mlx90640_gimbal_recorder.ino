#include <Arduino.h>
#include <LittleFS.h>
#include <Preferences.h>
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
constexpr bool PRINT_CSV = false;
constexpr uint8_t CSV_FRAME_DIVIDER = 4;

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
constexpr float MAX_MEASUREMENT_JUMP_PIXELS = 7.0f;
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

constexpr uint16_t RECORDING_TEMPERATURE_SCALE = 100;
constexpr uint32_t RECORDING_RATE_MILLIHZ = 2000;
constexpr uint32_t RECORDING_INTERVAL_MS = 500;
constexpr uint8_t RECORDING_QUEUE_LENGTH = 2;
constexpr uint8_t RECORDING_FLUSH_FRAMES = 2;
constexpr uint32_t RECORDING_MIN_FREE_BYTES = 4096;
constexpr uint32_t RECORDING_FRAME_MAGIC = 0x314D5246;
constexpr uint16_t RECORDING_FILE_VERSION = 1;
constexpr int16_t INVALID_RECORDED_TEMPERATURE = INT16_MIN;

#pragma pack(push, 1)
struct RecordingHeader {
  char magic[4];
  uint16_t version;
  uint16_t rows;
  uint16_t cols;
  uint16_t temperatureScale;
  uint32_t frameRateMilliHz;
  uint32_t frameRecordSize;
  uint32_t headerCrc32;
};

struct RecordedFrameHeader {
  uint32_t magic;
  uint32_t sequence;
  uint32_t deviceMillis;
};

struct QueuedRecordingFrame {
  RecordedFrameHeader header;
  int16_t temperatures[PIXEL_COUNT];
};
#pragma pack(pop)

static_assert(sizeof(RecordingHeader) == 24, "Unexpected recording header size");
static_assert(sizeof(RecordedFrameHeader) == 12,
              "Unexpected recording frame header size");
constexpr size_t RECORDING_FRAME_SIZE =
    sizeof(QueuedRecordingFrame) + sizeof(uint32_t);

Adafruit_MLX90640 mlx;
Preferences recordingPreferences;
float frame[PIXEL_COUNT];
uint16_t rawSubpage[834];
uint8_t receivedSubpageMask = 0;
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
uint32_t frameCounter = 0;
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
uint32_t thermalReadErrors = 0;
bool hasValidSceneMean = false;
float lastValidSceneMean = 0.0f;

File recordingFile;
SemaphoreHandle_t recordingMutex = nullptr;
QueueHandle_t recordingQueue = nullptr;
volatile bool recordingEnabled = false;
volatile bool recordingTaskBusy = false;
bool recordingStorageReady = false;
String activeRecordingName;
volatile uint32_t recordingSequence = 0;
uint32_t recordingNextSequence = 0;
uint32_t recordingDroppedFrames = 0;
uint32_t lastRecordingQueuedMs = 0;
uint8_t recordingSubpageMask = 0;
uint8_t recordingFramesSinceFlush = 0;
char serialCommandBuffer[96];
size_t serialCommandLength = 0;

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
  constexpr float dt = SERVO_TICK_MS / 1000.0f;
  while (true) {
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

bool locateHotTarget(float &targetX, float &targetY, float &maximumTemp,
                     float &sceneMean) {
  sceneMean = 0.0f;
  maximumTemp = -1000.0f;
  int validPixelCount = 0;

  for (int i = 0; i < PIXEL_COUNT; ++i) {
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
    if (visited[start] || !isfinite(frame[start]) || frame[start] <= threshold) {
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
          if (!visited[nextIndex] && isfinite(frame[nextIndex]) &&
              frame[nextIndex] > threshold) {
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
    const float physicalX = rawY;
    const float physicalY = (FRAME_COLS - 1) - rawX;
    const float deltaX = physicalX - predictedX;
    const float deltaY = physicalY - predictedY;
    const float distanceSquared = deltaX * deltaX + deltaY * deltaY;
    const bool associated = predictorAvailable &&
                            distanceSquared <= ASSOCIATION_RADIUS_PIXELS *
                                                   ASSOCIATION_RADIUS_PIXELS;
    // A distant region remains eligible, but updateTracker() requires it to
    // stay in the same place for several subpages before switching targets.
    const float metric = associated ? -distanceSquared : totalWeight;
    if (!bestFound || (associated && !bestAssociated) ||
        (associated == bestAssociated && metric > bestMetric)) {
      bestFound = true;
      bestAssociated = associated;
      bestMetric = metric;
      targetX = rawX;
      targetY = rawY;
    }
  }
  return bestFound;
}

bool frameIsPlausible(float sceneMean, float maximumTemp) {
  if (!isfinite(sceneMean) || !isfinite(maximumTemp) ||
      sceneMean < MIN_PLAUSIBLE_SCENE_MEAN_C ||
      sceneMean > MAX_PLAUSIBLE_SCENE_MEAN_C || maximumTemp < sceneMean ||
      maximumTemp > 300.0f) {
    return false;
  }
  return !hasValidSceneMean ||
         fabsf(sceneMean - lastValidSceneMean) <= MAX_SCENE_MEAN_STEP_C;
}

bool updateTracker(float rawTargetX, float rawTargetY) {
  const float measuredX = rawTargetY;
  const float measuredY = (FRAME_COLS - 1) - rawTargetX;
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
    const float jumpDistance = sqrtf(residualX * residualX + residualY * residualY);

    if (jumpDistance > MAX_MEASUREMENT_JUMP_PIXELS) {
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

void printCsvFrame() {
  for (int i = 0; i < PIXEL_COUNT; ++i) {
    if (i != 0) {
      Serial.write(',');
    }
    Serial.print(frame[i], 2);
  }
  Serial.write('\n');
}

int readThermalSubpage() {
  const int subpage = mlx.MLX90640_GetFrameData(0, rawSubpage);
  if (subpage < 0) {
    return subpage;
  }
  const float ambient = mlx.MLX90640_GetTa(rawSubpage, &mlx._params);
  mlx.MLX90640_CalculateTo(rawSubpage, &mlx._params, THERMAL_EMISSIVITY,
                           ambient - OPENAIR_TA_SHIFT, frame);
  receivedSubpageMask |= 1U << subpage;
  lastSubpage = subpage;
  return subpage;
}

uint32_t updateCrc32(uint32_t crc, const uint8_t *data, size_t length) {
  while (length-- > 0) {
    crc ^= *data++;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ (0xEDB88320UL & (0U - (crc & 1U)));
    }
  }
  return crc;
}

uint32_t calculateCrc32(const uint8_t *data, size_t length) {
  return ~updateCrc32(0xFFFFFFFFUL, data, length);
}

bool mountRecordingStorage() {
  if (LittleFS.begin(false)) {
    return true;
  }

  recordingPreferences.begin("thermal", false);
  const bool wasInitialized =
      recordingPreferences.getBool("fs_ready", false);
  recordingPreferences.end();
  if (wasInitialized || !LittleFS.format() || !LittleFS.begin(false)) {
    return false;
  }

  recordingPreferences.begin("thermal", false);
  recordingPreferences.putBool("fs_ready", true);
  recordingPreferences.end();
  return true;
}

bool validRecordingName(const String &name) {
  return name.startsWith("/thermal_") && name.endsWith(".tcir") &&
         name.indexOf("..") < 0;
}

String nextRecordingName() {
  recordingPreferences.begin("thermal", false);
  const uint32_t session =
      recordingPreferences.getUInt("session", 0) + 1;
  recordingPreferences.putUInt("session", session);
  recordingPreferences.end();

  char name[32];
  snprintf(name, sizeof(name), "/thermal_%06lu.tcir",
           static_cast<unsigned long>(session));
  return String(name);
}

bool writeRecordingHeader(File &file) {
  RecordingHeader header = {{'T', 'C', 'I', 'R'},
                            RECORDING_FILE_VERSION,
                            FRAME_ROWS,
                            FRAME_COLS,
                            RECORDING_TEMPERATURE_SCALE,
                            RECORDING_RATE_MILLIHZ,
                            RECORDING_FRAME_SIZE,
                            0};
  header.headerCrc32 = calculateCrc32(
      reinterpret_cast<const uint8_t *>(&header),
      offsetof(RecordingHeader, headerCrc32));
  return file.write(reinterpret_cast<const uint8_t *>(&header),
                    sizeof(header)) == sizeof(header);
}

void waitForRecordingTask() {
  const uint32_t startedMs = millis();
  while ((recordingTaskBusy ||
          (recordingQueue && uxQueueMessagesWaiting(recordingQueue) > 0)) &&
         millis() - startedMs < 2000) {
    delay(1);
  }
}

void stopRecording(bool announce = true) {
  recordingEnabled = false;
  waitForRecordingTask();

  if (recordingMutex) {
    xSemaphoreTake(recordingMutex, portMAX_DELAY);
  }
  if (recordingFile) {
    recordingFile.flush();
    recordingFile.close();
  }
  if (recordingMutex) {
    xSemaphoreGive(recordingMutex);
  }

  if (announce) {
    Serial.printf("@STOPPED,%s,%lu\n", activeRecordingName.c_str(),
                  static_cast<unsigned long>(recordingSequence));
  }
}

bool startRecording() {
  stopRecording(false);
  if (!recordingStorageReady) {
    Serial.println("@ERROR,littlefs_not_ready");
    return false;
  }
  if (LittleFS.totalBytes() - LittleFS.usedBytes() <
      RECORDING_FRAME_SIZE + RECORDING_MIN_FREE_BYTES) {
    Serial.println("@ERROR,filesystem_full");
    return false;
  }

  activeRecordingName = nextRecordingName();
  xSemaphoreTake(recordingMutex, portMAX_DELAY);
  recordingFile = LittleFS.open(activeRecordingName, FILE_WRITE);
  const bool opened =
      recordingFile && writeRecordingHeader(recordingFile);
  if (!opened) {
    if (recordingFile) {
      recordingFile.close();
    }
    LittleFS.remove(activeRecordingName);
  } else {
    recordingFile.flush();
  }
  xSemaphoreGive(recordingMutex);

  if (!opened) {
    Serial.println("@ERROR,cannot_create_recording");
    return false;
  }

  recordingSequence = 0;
  recordingNextSequence = 0;
  recordingDroppedFrames = 0;
  recordingFramesSinceFlush = 0;
  recordingSubpageMask = 0;
  lastRecordingQueuedMs = 0;
  recordingEnabled = true;
  Serial.printf("@STARTED,%s\n", activeRecordingName.c_str());
  return true;
}

void recordingWriterTask(void *) {
  QueuedRecordingFrame queuedFrame;
  while (true) {
    if (xQueueReceive(recordingQueue, &queuedFrame, portMAX_DELAY) != pdTRUE) {
      continue;
    }
    recordingTaskBusy = true;
    if (!recordingEnabled) {
      recordingTaskBusy = false;
      continue;
    }

    uint32_t crc = updateCrc32(
        0xFFFFFFFFUL,
        reinterpret_cast<const uint8_t *>(&queuedFrame),
        sizeof(queuedFrame));
    crc = ~crc;

    xSemaphoreTake(recordingMutex, portMAX_DELAY);
    const bool enoughSpace =
        LittleFS.totalBytes() - LittleFS.usedBytes() >=
        RECORDING_FRAME_SIZE + RECORDING_MIN_FREE_BYTES;
    const bool written =
        enoughSpace && recordingFile &&
        recordingFile.write(
            reinterpret_cast<const uint8_t *>(&queuedFrame),
            sizeof(queuedFrame)) == sizeof(queuedFrame) &&
        recordingFile.write(reinterpret_cast<const uint8_t *>(&crc),
                            sizeof(crc)) == sizeof(crc);
    if (written) {
      ++recordingSequence;
      if (++recordingFramesSinceFlush >= RECORDING_FLUSH_FRAMES) {
        recordingFile.flush();
        recordingFramesSinceFlush = 0;
      }
    } else {
      recordingEnabled = false;
      if (recordingFile) {
        recordingFile.flush();
        recordingFile.close();
      }
    }
    xSemaphoreGive(recordingMutex);

    if (!written) {
      Serial.println(enoughSpace ? "@ERROR,flash_write_failed"
                                 : "@ERROR,filesystem_full");
    }
    recordingTaskBusy = false;
  }
}

void queueRecordingFrame() {
  if (!recordingEnabled ||
      millis() - lastRecordingQueuedMs < RECORDING_INTERVAL_MS) {
    return;
  }

  QueuedRecordingFrame queuedFrame;
  queuedFrame.header = {RECORDING_FRAME_MAGIC, recordingNextSequence,
                        millis()};
  int validPixels = 0;
  for (int i = 0; i < PIXEL_COUNT; ++i) {
    const float value = frame[i];
    if (!isfinite(value) || value < -327.67f || value > 327.67f) {
      queuedFrame.temperatures[i] = INVALID_RECORDED_TEMPERATURE;
    } else {
      queuedFrame.temperatures[i] = static_cast<int16_t>(
          lroundf(value * RECORDING_TEMPERATURE_SCALE));
      ++validPixels;
    }
  }
  if (validPixels < PIXEL_COUNT * 9 / 10) {
    return;
  }

  if (xQueueSend(recordingQueue, &queuedFrame, 0) == pdTRUE) {
    ++recordingNextSequence;
    lastRecordingQueuedMs = millis();
  } else {
    ++recordingDroppedFrames;
  }
}

void listRecordings() {
  xSemaphoreTake(recordingMutex, portMAX_DELAY);
  Serial.printf("@LIST_BEGIN,%u,%u\n", LittleFS.usedBytes(),
                LittleFS.totalBytes());
  File root = LittleFS.open("/");
  File file = root.openNextFile();
  while (file) {
    String name = file.name();
    if (!name.startsWith("/")) {
      name = "/" + name;
    }
    if (validRecordingName(name)) {
      Serial.printf("@FILE,%s,%u\n", name.c_str(), file.size());
    }
    file = root.openNextFile();
  }
  xSemaphoreGive(recordingMutex);
  Serial.println("@LIST_END");
}

void sendRecording(const String &name) {
  if (!validRecordingName(name)) {
    Serial.println("@ERROR,invalid_filename");
    return;
  }
  stopRecording(false);
  xSemaphoreTake(recordingMutex, portMAX_DELAY);
  File file = LittleFS.open(name, FILE_READ);
  if (!file) {
    xSemaphoreGive(recordingMutex);
    Serial.println("@ERROR,file_not_found");
    return;
  }

  const size_t size = file.size();
  Serial.printf("@DATA,%s,%u\n", name.c_str(), size);
  uint8_t buffer[512];
  while (file.available()) {
    const size_t count = file.read(buffer, sizeof(buffer));
    if (count == 0) {
      break;
    }
    Serial.write(buffer, count);
  }
  file.close();
  xSemaphoreGive(recordingMutex);
  Serial.print("\n@DATA_END\n");
}

void deleteRecording(const String &name) {
  if (!validRecordingName(name) ||
      (recordingEnabled && name == activeRecordingName)) {
    Serial.println("@ERROR,invalid_or_active_filename");
    return;
  }
  xSemaphoreTake(recordingMutex, portMAX_DELAY);
  const bool deleted = LittleFS.remove(name);
  xSemaphoreGive(recordingMutex);
  Serial.println(deleted ? "@DELETED" : "@ERROR,delete_failed");
}

void printRecordingStatus() {
  if (!recordingStorageReady) {
    Serial.println("@ERROR,littlefs_not_ready");
    return;
  }
  xSemaphoreTake(recordingMutex, portMAX_DELAY);
  const size_t usedBytes = LittleFS.usedBytes();
  const size_t totalBytes = LittleFS.totalBytes();
  xSemaphoreGive(recordingMutex);
  Serial.printf("@STATUS,recording=%d,file=%s,frames=%lu,used=%u,total=%u,"
                "read_errors=%lu,dropped=%lu\n",
                recordingEnabled, activeRecordingName.c_str(),
                static_cast<unsigned long>(recordingSequence),
                usedBytes, totalBytes,
                static_cast<unsigned long>(thermalReadErrors),
                static_cast<unsigned long>(recordingDroppedFrames));
}

void handleCommand(const String &command) {
  if (!recordingStorageReady && command != "STATUS") {
    Serial.println("@ERROR,littlefs_not_ready");
    return;
  }
  if (command == "LIST") {
    listRecordings();
  } else if (command == "STATUS") {
    printRecordingStatus();
  } else if (command == "STOP") {
    stopRecording();
  } else if (command == "START") {
    startRecording();
  } else if (command.startsWith("GET,")) {
    sendRecording(command.substring(4));
  } else if (command.startsWith("DELETE,")) {
    deleteRecording(command.substring(7));
  } else if (!command.isEmpty()) {
    Serial.println("@ERROR,unknown_command");
  }
}

void pollSerialCommands() {
  while (Serial.available()) {
    const char value = static_cast<char>(Serial.read());
    if (value == '\n' || value == '\r') {
      if (serialCommandLength > 0) {
        serialCommandBuffer[serialCommandLength] = '\0';
        handleCommand(String(serialCommandBuffer));
        serialCommandLength = 0;
      }
    } else if (serialCommandLength + 1 < sizeof(serialCommandBuffer)) {
      serialCommandBuffer[serialCommandLength++] = value;
    } else {
      serialCommandLength = 0;
      Serial.println("@ERROR,command_too_long");
    }
  }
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
        Wire.setTimeOut(2000);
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

bool reduceI2cSpeed() {
  if (activeI2CFrequency >= I2C_TURBO_FREQUENCY) {
    activeI2CFrequency = I2C_FAST_FREQUENCY;
  } else if (activeI2CFrequency >= I2C_FAST_FREQUENCY) {
    activeI2CFrequency = I2C_MEDIUM_FREQUENCY;
  } else if (activeI2CFrequency >= I2C_MEDIUM_FREQUENCY) {
    activeI2CFrequency = I2C_SAFE_FREQUENCY;
  } else {
    return false;
  }
  Wire.setClock(activeI2CFrequency);
  configureSensorForBusSpeed();
  receivedSubpageMask = 0;
  recordingSubpageMask = 0;
  discardFrames = 2;
  Serial.printf("# INIT: I2C fallback to %lu Hz\n", activeI2CFrequency);
  return true;
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(200);
  Serial.printf("# RESET: esp_reason=%d\n", static_cast<int>(esp_reset_reason()));

  recordingStorageReady = mountRecordingStorage();
  if (recordingStorageReady) {
    recordingMutex = xSemaphoreCreateMutex();
    recordingQueue =
        xQueueCreate(RECORDING_QUEUE_LENGTH, sizeof(QueuedRecordingFrame));
    if (!recordingMutex || !recordingQueue ||
        xTaskCreatePinnedToCore(recordingWriterTask, "thermal_writer", 4096,
                                nullptr, 0, nullptr, 1) != pdPASS) {
      recordingStorageReady = false;
      Serial.println("@ERROR,recording_task_init_failed");
    } else {
      Serial.printf("@READY,used=%u,total=%u\n", LittleFS.usedBytes(),
                    LittleFS.totalBytes());
    }
  } else {
    Serial.println("@ERROR,littlefs_mount_failed");
  }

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

  if (recordingStorageReady) {
    startRecording();
  }

  Serial.printf("# MLX90640 gimbal recorder ready, I2C=%lu Hz\n",
                activeI2CFrequency);
}

void loop() {
  pollSerialCommands();

  const uint32_t readStartedUs = micros();
  const int subpage = readThermalSubpage();
  if (subpage < 0) {
    ++thermalReadErrors;
    if (reduceI2cSpeed()) {
      return;
    }
    Serial.println("# ERROR: failed to read frame");
    delay(10);
    return;
  }
  recordingSubpageMask |= 1U << subpage;
  const bool completeRecordingFrame = recordingSubpageMask == 0x03;
  if (completeRecordingFrame) {
    recordingSubpageMask = 0;
  }
  lastReadMs = (micros() - readStartedUs) / 1000.0f;
  averageReadMs = averageReadMs == 0.0f
                      ? lastReadMs
                      : averageReadMs * 0.9f + lastReadMs * 0.1f;
  ++frameCounter;
  ++fpsWindowFrames;
  const uint32_t fpsElapsedMs = millis() - fpsWindowStartMs;
  if (fpsElapsedMs >= 1000) {
    measuredFps = fpsWindowFrames * 1000.0f / fpsElapsedMs;
    fpsWindowFrames = 0;
    fpsWindowStartMs = millis();
  }

  if (receivedSubpageMask != 0x03) {
    return;
  }

  float targetX = 0.0f;
  float targetY = 0.0f;
  float maximumTemp = 0.0f;
  float sceneMean = 0.0f;
  bool targetFound = locateHotTarget(targetX, targetY, maximumTemp, sceneMean);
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
      targetAccepted = updateTracker(targetX, targetY);
    }
  }

  if (completeRecordingFrame && frameValid) {
    queueRecordingFrame();
  }

  if (millis() - lastStatusMs >= 1000) {
    lastStatusMs = millis();
    Serial.printf("# CTRL page=%d valid=%d found=%d accepted=%d x=%.2f y=%.2f "
                  "mean=%.2f max=%.2f "
                  "delta=%.2f update_hz=%.1f page_ms=%.1f i2c=%lu "
                  "rejected=%lu pan_us=%.0f tilt_us=%.0f "
                  "recording=%d recorded=%lu drop=%lu\n",
                  lastSubpage, frameValid, targetFound, targetAccepted, targetX,
                  targetY, sceneMean, maximumTemp,
                  maximumTemp - sceneMean, measuredFps, averageReadMs,
                  activeI2CFrequency, rejectedFrameCount,
                  panPulseUs, tiltPulseUs, recordingEnabled,
                  static_cast<unsigned long>(recordingSequence),
                  static_cast<unsigned long>(recordingDroppedFrames));
  }

  if (PRINT_CSV && frameValid && frameCounter % CSV_FRAME_DIVIDER == 0) {
    printCsvFrame();
  }
  delay(1);  // Allow the ESP32 idle task to service the task watchdog.
}
