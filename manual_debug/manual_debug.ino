#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MLX90640.h>

constexpr int SDA_PIN = 19;
constexpr int SCL_PIN = 18;
constexpr int PAN_SERVO_PIN = 25;
constexpr int TILT_SERVO_PIN = 26;
constexpr uint8_t MLX_ADDRESS = 0x33;
constexpr uint32_t I2C_FREQUENCY = 100000;
constexpr uint32_t SERIAL_BAUD = 921600;
constexpr uint32_t SERVO_FREQUENCY = 50;
constexpr uint8_t SERVO_RESOLUTION_BITS = 14;
constexpr uint32_t SERVO_MAX_DUTY = (1UL << SERVO_RESOLUTION_BITS) - 1;
constexpr float SERVO_PERIOD_US = 1000000.0f / SERVO_FREQUENCY;
constexpr float SERVO_MIN_US = 1000.0f;
constexpr float SERVO_MAX_US = 2000.0f;
constexpr float SERVO_CENTER_US = 1500.0f;
constexpr int FRAME_ROWS = 24;
constexpr int FRAME_COLS = 32;
constexpr int PIXEL_COUNT = FRAME_ROWS * FRAME_COLS;

Adafruit_MLX90640 mlx;
float frame[PIXEL_COUNT];
float panPulseUs = SERVO_CENTER_US;
float tiltPulseUs = SERVO_CENTER_US;
bool monitorEnabled = false;
bool streamEnabled = false;
bool sensorReady = false;
uint32_t monitorIntervalMs = 1000;
uint32_t lastMonitorMs = 0;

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

uint32_t pulseToDuty(float pulseUs) {
  pulseUs = constrain(pulseUs, SERVO_MIN_US, SERVO_MAX_US);
  return lroundf(pulseUs * SERVO_MAX_DUTY / SERVO_PERIOD_US);
}

void writePan(float pulseUs) {
  panPulseUs = constrain(pulseUs, SERVO_MIN_US, SERVO_MAX_US);
  ledcWrite(PAN_SERVO_PIN, pulseToDuty(panPulseUs));
  Serial.printf("# SERVO pan=%.0f us\n", panPulseUs);
}

void writeTilt(float pulseUs) {
  tiltPulseUs = constrain(pulseUs, SERVO_MIN_US, SERVO_MAX_US);
  ledcWrite(TILT_SERVO_PIN, pulseToDuty(tiltPulseUs));
  Serial.printf("# SERVO tilt=%.0f us\n", tiltPulseUs);
}

bool readFrame() {
  if (!sensorReady) {
    Serial.println("# ERROR sensor is not initialized");
    return false;
  }
  if (mlx.getFrame(frame) != 0) {
    Serial.println("# ERROR frame read failed");
    return false;
  }
  return true;
}

void reportHotspot(bool dumpFrame) {
  if (!readFrame()) {
    return;
  }

  float sum = 0.0f;
  float maximum = -1000.0f;
  int maximumIndex = 0;
  for (int i = 0; i < PIXEL_COUNT; ++i) {
    if (!isfinite(frame[i])) {
      continue;
    }
    sum += frame[i];
    if (frame[i] > maximum) {
      maximum = frame[i];
      maximumIndex = i;
    }
  }
  const float mean = sum / PIXEL_COUNT;
  const int maxRow = maximumIndex / FRAME_COLS;
  const int maxCol = maximumIndex % FRAME_COLS;

  const float errorX = maxCol - (FRAME_COLS - 1) * 0.5f;
  const float errorY = maxRow - (FRAME_ROWS - 1) * 0.5f;
  Serial.printf("# HOT x=%d y=%d max=%.2f mean=%.2f delta=%.2f "
                "error=(%+.1f,%+.1f)\n",
                maxCol, maxRow, maximum, mean, maximum - mean, errorX,
                errorY);

  if (dumpFrame) {
    for (int i = 0; i < PIXEL_COUNT; ++i) {
      if (i != 0) {
        Serial.write(',');
      }
      Serial.print(frame[i], 2);
    }
    Serial.write('\n');
  }
}

void scanI2c() {
  Serial.println("# I2C scan");
  int found = 0;
  for (uint8_t address = 1; address < 127; ++address) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      Serial.printf("# I2C found 0x%02X\n", address);
      ++found;
    }
  }
  Serial.printf("# I2C total=%d\n", found);
}

void printHelp() {
  Serial.println("# Commands:");
  Serial.println("#   h                 help");
  Serial.println("#   c                 center both servos (1500 us)");
  Serial.println("#   p <us>            set pan GPIO25, e.g. p 1400");
  Serial.println("#   t <us>            set tilt GPIO26, e.g. t 1600");
  Serial.println("#   b <pan> <tilt>    set both servos");
  Serial.println("#   r                 read one frame and report hottest pixel");
  Serial.println("#   d                 read one frame and dump 768 CSV values");
  Serial.println("#   m <ms>            monitor hotspot repeatedly, e.g. m 1000");
  Serial.println("#   v                 stream CSV frames for thermal_viewer.py");
  Serial.println("#   x                 stop monitor");
  Serial.println("#   i                 scan I2C addresses");
  Serial.println("# Coordinates: x=0..31 left-right, y=0..23 top-bottom");
}

void handleCommand(String command) {
  command.trim();
  if (command.length() == 0) {
    return;
  }

  char op = command.charAt(0);
  float first = 0.0f;
  float second = 0.0f;

  switch (op) {
    case 'h':
      printHelp();
      break;
    case 'c':
      writePan(SERVO_CENTER_US);
      writeTilt(SERVO_CENTER_US);
      break;
    case 'p':
      if (sscanf(command.c_str() + 1, "%f", &first) == 1) {
        writePan(first);
      } else {
        Serial.println("# ERROR usage: p <microseconds>");
      }
      break;
    case 't':
      if (sscanf(command.c_str() + 1, "%f", &first) == 1) {
        writeTilt(first);
      } else {
        Serial.println("# ERROR usage: t <microseconds>");
      }
      break;
    case 'b':
      if (sscanf(command.c_str() + 1, "%f %f", &first, &second) == 2) {
        writePan(first);
        writeTilt(second);
      } else {
        Serial.println("# ERROR usage: b <pan_us> <tilt_us>");
      }
      break;
    case 'r':
      reportHotspot(false);
      break;
    case 'd':
      reportHotspot(true);
      break;
    case 'm':
      if (sscanf(command.c_str() + 1, "%f", &first) == 1 && first >= 100) {
        monitorIntervalMs = static_cast<uint32_t>(first);
      }
      monitorEnabled = true;
      lastMonitorMs = 0;
      Serial.printf("# MONITOR interval=%lu ms\n", monitorIntervalMs);
      break;
    case 'v':
      streamEnabled = true;
      monitorEnabled = false;
      Serial.println("# STREAM started; send x to stop");
      break;
    case 'x':
      monitorEnabled = false;
      streamEnabled = false;
      Serial.println("# MONITOR stopped");
      break;
    case 'i':
      scanI2c();
      break;
    default:
      Serial.println("# ERROR unknown command; send h for help");
      break;
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial.setTimeout(100);
  delay(300);

  recoverI2cBus();
  if (!Wire.begin(SDA_PIN, SCL_PIN, I2C_FREQUENCY)) {
    Serial.println("# ERROR I2C begin failed");
  } else if (!mlx.begin(MLX_ADDRESS, &Wire)) {
    Serial.println("# ERROR MLX90640 init failed");
  } else {
    mlx.setMode(MLX90640_CHESS);
    mlx.setResolution(MLX90640_ADC_18BIT);
    mlx.setRefreshRate(MLX90640_4_HZ);
    sensorReady = true;
    Serial.println("# MLX90640 manual debug ready");
  }

  bool panReady = ledcAttach(PAN_SERVO_PIN, SERVO_FREQUENCY,
                             SERVO_RESOLUTION_BITS);
  bool tiltReady = ledcAttach(TILT_SERVO_PIN, SERVO_FREQUENCY,
                              SERVO_RESOLUTION_BITS);
  if (panReady && tiltReady) {
    ledcWrite(PAN_SERVO_PIN, pulseToDuty(SERVO_CENTER_US));
    ledcWrite(TILT_SERVO_PIN, pulseToDuty(SERVO_CENTER_US));
  }
  Serial.printf("# PWM pan=%d tilt=%d\n", panReady, tiltReady);
  printHelp();
}

void loop() {
  if (Serial.available()) {
    handleCommand(Serial.readStringUntil('\n'));
  }

  if (monitorEnabled && millis() - lastMonitorMs >= monitorIntervalMs) {
    lastMonitorMs = millis();
    reportHotspot(false);
  }

  if (streamEnabled) {
    reportHotspot(true);
  }
}
