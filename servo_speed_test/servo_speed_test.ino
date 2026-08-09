#include <Arduino.h>

constexpr int PAN_SERVO_PIN = 25;
constexpr int TILT_SERVO_PIN = 26;
constexpr uint32_t SERVO_FREQUENCY = 50;
constexpr uint8_t SERVO_RESOLUTION_BITS = 14;
constexpr uint32_t SERVO_MAX_DUTY = (1UL << SERVO_RESOLUTION_BITS) - 1;
constexpr float SERVO_PERIOD_US = 1000000.0f / SERVO_FREQUENCY;

constexpr float CENTER_US = 1500.0f;
constexpr float TEST_MIN_US = 1200.0f;
constexpr float TEST_MAX_US = 1800.0f;
constexpr uint32_t SETTLE_MS = 1200;

void writePulse(int pin, float pulseUs) {
  const uint32_t duty = lroundf(pulseUs * SERVO_MAX_DUTY / SERVO_PERIOD_US);
  ledcWrite(pin, duty);
}

void moveAndReport(const char *axis, int pin, float pulseUs) {
  const uint32_t started = millis();
  writePulse(pin, pulseUs);
  Serial.printf("# MOVE axis=%s pulse_us=%.0f t_ms=%lu\n", axis, pulseUs,
                started);
  delay(SETTLE_MS);
  Serial.printf("# SETTLED axis=%s pulse_us=%.0f elapsed_ms=%lu\n", axis,
                pulseUs, millis() - started);
}

void setup() {
  Serial.begin(115200);
  delay(300);

  const bool panReady = ledcAttach(PAN_SERVO_PIN, SERVO_FREQUENCY,
                                   SERVO_RESOLUTION_BITS);
  const bool tiltReady = ledcAttach(TILT_SERVO_PIN, SERVO_FREQUENCY,
                                    SERVO_RESOLUTION_BITS);
  Serial.printf("# PWM pan=%d tilt=%d\n", panReady, tiltReady);
  if (!panReady || !tiltReady) {
    while (true) {
      Serial.println("# ERROR PWM initialization failed");
      delay(1000);
    }
  }

  writePulse(PAN_SERVO_PIN, CENTER_US);
  writePulse(TILT_SERVO_PIN, CENTER_US);
  Serial.println("# SERVO SPEED TEST ready");
  Serial.println("# One axis moves at a time: 1500 -> 1800 -> 1200 -> 1500 us");
  delay(1000);
}

void loop() {
  moveAndReport("PAN", PAN_SERVO_PIN, TEST_MAX_US);
  moveAndReport("PAN", PAN_SERVO_PIN, TEST_MIN_US);
  moveAndReport("PAN", PAN_SERVO_PIN, CENTER_US);

  moveAndReport("TILT", TILT_SERVO_PIN, TEST_MAX_US);
  moveAndReport("TILT", TILT_SERVO_PIN, TEST_MIN_US);
  moveAndReport("TILT", TILT_SERVO_PIN, CENTER_US);
}
