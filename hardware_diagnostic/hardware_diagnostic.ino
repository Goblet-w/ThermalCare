#include <Arduino.h>
#include <Wire.h>

constexpr int SDA_PIN = 19;
constexpr int SCL_PIN = 18;
constexpr int PAN_SERVO_PIN = 25;
constexpr int TILT_SERVO_PIN = 26;
constexpr uint32_t SERVO_FREQUENCY = 50;
constexpr uint8_t SERVO_RESOLUTION_BITS = 14;
constexpr uint32_t SERVO_MAX_DUTY = (1UL << SERVO_RESOLUTION_BITS) - 1;
constexpr float SERVO_PERIOD_US = 1000000.0f / SERVO_FREQUENCY;

void writeServoPulse(int pin, float pulseUs) {
  uint32_t duty = lroundf(pulseUs * SERVO_MAX_DUTY / SERVO_PERIOD_US);
  ledcWrite(pin, duty);
}

bool mlx90640Present() {
  Wire.beginTransmission(0x33);
  return Wire.endTransmission() == 0;
}

void moveAndReport(const char *label, float panUs, float tiltUs) {
  Serial.printf("# MOVE %s pan=%.0f tilt=%.0f\n", label, panUs, tiltUs);
  writeServoPulse(PAN_SERVO_PIN, panUs);
  writeServoPulse(TILT_SERVO_PIN, tiltUs);
  delay(800);
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("# DIAG boot");

  bool panReady = ledcAttach(PAN_SERVO_PIN, SERVO_FREQUENCY,
                             SERVO_RESOLUTION_BITS);
  bool tiltReady = ledcAttach(TILT_SERVO_PIN, SERVO_FREQUENCY,
                              SERVO_RESOLUTION_BITS);
  Serial.printf("# PWM pan=%d tilt=%d\n", panReady, tiltReady);

  if (!panReady || !tiltReady) {
    Serial.println("# ERROR PWM initialization failed");
    return;
  }

  moveAndReport("center", 1500, 1500);
  moveAndReport("pan-left", 1400, 1500);
  moveAndReport("pan-right", 1600, 1500);
  moveAndReport("pan-center", 1500, 1500);
  moveAndReport("tilt-up", 1500, 1400);
  moveAndReport("tilt-down", 1500, 1600);
  moveAndReport("center", 1500, 1500);

  bool wireReady = Wire.begin(SDA_PIN, SCL_PIN, 100000);
  Serial.printf("# I2C begin=%d address_0x33=%d\n", wireReady,
                wireReady && mlx90640Present());
}

void loop() {
  static uint32_t lastReportMs = 0;
  static uint32_t lastMoveMs = 0;
  static uint8_t phase = 0;

  if (millis() - lastMoveMs >= 2000) {
    lastMoveMs = millis();
    switch (phase) {
      case 0: moveAndReport("pan-left", 1450, 1500); break;
      case 1: moveAndReport("pan-right", 1550, 1500); break;
      case 2: moveAndReport("center", 1500, 1500); break;
      case 3: moveAndReport("tilt-up", 1500, 1450); break;
      case 4: moveAndReport("tilt-down", 1500, 1550); break;
      default: moveAndReport("center", 1500, 1500); break;
    }
    phase = (phase + 1) % 6;
  }

  if (millis() - lastReportMs >= 1000) {
    lastReportMs = millis();
    Serial.printf("# HEARTBEAT uptime_ms=%lu address_0x33=%d\n",
                  millis(), mlx90640Present());
  }
}
