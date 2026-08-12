#include <Arduino.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_MLX90640.h>

constexpr int SDA_PIN = 19;
constexpr int SCL_PIN = 18;
constexpr uint32_t I2C_FREQUENCY = 1000000;
constexpr uint32_t SERIAL_BAUD = 921600;
constexpr int FRAME_ROWS = 24;
constexpr int FRAME_COLS = 32;
constexpr int PIXEL_COUNT = FRAME_ROWS * FRAME_COLS;
constexpr uint16_t TEMPERATURE_SCALE = 100;
constexpr uint32_t FRAME_RATE_MILLIHZ = 4000;
constexpr uint32_t MIN_FREE_BYTES = 4096;
constexpr uint8_t FLUSH_EVERY_FRAMES = 4;

constexpr uint32_t FRAME_MAGIC = 0x314D5246;  // "FRM1" little-endian
constexpr uint16_t FILE_VERSION = 1;
constexpr int16_t INVALID_TEMPERATURE = INT16_MIN;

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

struct FrameHeader {
  uint32_t magic;
  uint32_t sequence;
  uint32_t deviceMillis;
};
#pragma pack(pop)

static_assert(sizeof(RecordingHeader) == 24, "Unexpected recording header size");
static_assert(sizeof(FrameHeader) == 12, "Unexpected frame header size");

constexpr size_t FRAME_RECORD_SIZE =
    sizeof(FrameHeader) + PIXEL_COUNT * sizeof(int16_t) + sizeof(uint32_t);

Adafruit_MLX90640 mlx;
Preferences preferences;
File recordingFile;
float temperatures[PIXEL_COUNT];
int16_t encodedTemperatures[PIXEL_COUNT];

bool sensorReady = false;
bool recording = false;
uint32_t frameSequence = 0;
uint8_t framesSinceFlush = 0;
uint32_t readErrors = 0;
String activeFileName;

bool mountFileSystemSafely() {
  if (LittleFS.begin(false)) {
    return true;
  }

  preferences.begin("thermal", false);
  const bool wasInitialized = preferences.getBool("fs_ready", false);
  preferences.end();
  if (wasInitialized) {
    return false;
  }

  if (!LittleFS.format() || !LittleFS.begin(false)) {
    return false;
  }
  preferences.begin("thermal", false);
  preferences.putBool("fs_ready", true);
  preferences.end();
  return true;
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

bool initializeSensor() {
  Wire.end();
  Wire.setBufferSize(1024);
  if (!Wire.begin(SDA_PIN, SCL_PIN, I2C_FREQUENCY)) {
    return false;
  }
  Wire.setTimeOut(250);
  if (!mlx.begin(MLX90640_I2CADDR_DEFAULT, &Wire)) {
    return false;
  }
  mlx.setMode(MLX90640_CHESS);
  mlx.setResolution(MLX90640_ADC_16BIT);
  mlx.setRefreshRate(MLX90640_8_HZ);
  return true;
}

bool validRecordingName(const String &name) {
  return name.startsWith("/thermal_") && name.endsWith(".tcir") &&
         name.indexOf("..") < 0;
}

String nextRecordingName() {
  preferences.begin("thermal", false);
  uint32_t session = preferences.getUInt("session", 0) + 1;
  preferences.putUInt("session", session);
  preferences.end();

  char name[32];
  snprintf(name, sizeof(name), "/thermal_%06lu.tcir",
           static_cast<unsigned long>(session));
  return String(name);
}

bool writeRecordingHeader(File &file) {
  RecordingHeader header = {{'T', 'C', 'I', 'R'},
                            FILE_VERSION,
                            FRAME_ROWS,
                            FRAME_COLS,
                            TEMPERATURE_SCALE,
                            FRAME_RATE_MILLIHZ,
                            FRAME_RECORD_SIZE,
                            0};
  header.headerCrc32 = calculateCrc32(
      reinterpret_cast<const uint8_t *>(&header),
      offsetof(RecordingHeader, headerCrc32));
  return file.write(reinterpret_cast<const uint8_t *>(&header),
                    sizeof(header)) == sizeof(header);
}

void stopRecording(bool announce = true) {
  if (recordingFile) {
    recordingFile.flush();
    recordingFile.close();
  }
  if (announce) {
    Serial.printf("@STOPPED,%s,%lu\n", activeFileName.c_str(),
                  static_cast<unsigned long>(frameSequence));
  }
  recording = false;
}

bool startRecording() {
  stopRecording(false);
  if (!sensorReady) {
    sensorReady = initializeSensor();
  }
  if (!sensorReady) {
    Serial.println("@ERROR,sensor_not_ready");
    return false;
  }
  if (LittleFS.totalBytes() - LittleFS.usedBytes() <
      FRAME_RECORD_SIZE + MIN_FREE_BYTES) {
    Serial.println("@ERROR,filesystem_full");
    return false;
  }

  activeFileName = nextRecordingName();
  recordingFile = LittleFS.open(activeFileName, FILE_WRITE);
  if (!recordingFile || !writeRecordingHeader(recordingFile)) {
    if (recordingFile) {
      recordingFile.close();
    }
    LittleFS.remove(activeFileName);
    Serial.println("@ERROR,cannot_create_recording");
    return false;
  }
  recordingFile.flush();
  frameSequence = 0;
  framesSinceFlush = 0;
  recording = true;
  Serial.printf("@STARTED,%s\n", activeFileName.c_str());
  return true;
}

bool encodeFrame() {
  int validPixels = 0;
  for (int i = 0; i < PIXEL_COUNT; ++i) {
    const float value = temperatures[i];
    if (!isfinite(value) || value < -327.67f || value > 327.67f) {
      encodedTemperatures[i] = INVALID_TEMPERATURE;
      continue;
    }
    encodedTemperatures[i] = static_cast<int16_t>(lroundf(value * TEMPERATURE_SCALE));
    ++validPixels;
  }
  return validPixels >= PIXEL_COUNT * 9 / 10;
}

bool writeFrame() {
  if (LittleFS.totalBytes() - LittleFS.usedBytes() <
      FRAME_RECORD_SIZE + MIN_FREE_BYTES) {
    Serial.println("@ERROR,filesystem_full");
    stopRecording();
    return false;
  }

  FrameHeader frameHeader = {FRAME_MAGIC, frameSequence, millis()};
  uint32_t crc = updateCrc32(
      0xFFFFFFFFUL, reinterpret_cast<const uint8_t *>(&frameHeader),
      sizeof(frameHeader));
  crc = updateCrc32(crc,
                    reinterpret_cast<const uint8_t *>(encodedTemperatures),
                    sizeof(encodedTemperatures));
  crc = ~crc;

  bool written =
      recordingFile.write(reinterpret_cast<const uint8_t *>(&frameHeader),
                          sizeof(frameHeader)) == sizeof(frameHeader) &&
      recordingFile.write(
          reinterpret_cast<const uint8_t *>(encodedTemperatures),
          sizeof(encodedTemperatures)) == sizeof(encodedTemperatures) &&
      recordingFile.write(reinterpret_cast<const uint8_t *>(&crc),
                          sizeof(crc)) == sizeof(crc);
  if (!written) {
    Serial.println("@ERROR,flash_write_failed");
    stopRecording();
    return false;
  }

  ++frameSequence;
  if (++framesSinceFlush >= FLUSH_EVERY_FRAMES) {
    recordingFile.flush();
    framesSinceFlush = 0;
  }
  return true;
}

void listRecordings() {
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
  Serial.println("@LIST_END");
}

void sendRecording(const String &name) {
  if (!validRecordingName(name)) {
    Serial.println("@ERROR,invalid_filename");
    return;
  }
  stopRecording(false);
  File file = LittleFS.open(name, FILE_READ);
  if (!file) {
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
  Serial.print("\n@DATA_END\n");
}

void deleteRecording(const String &name) {
  if (!validRecordingName(name) || (recording && name == activeFileName)) {
    Serial.println("@ERROR,invalid_or_active_filename");
    return;
  }
  Serial.println(LittleFS.remove(name) ? "@DELETED" : "@ERROR,delete_failed");
}

void printStatus() {
  Serial.printf("@STATUS,recording=%d,file=%s,frames=%lu,used=%u,total=%u,"
                "read_errors=%lu\n",
                recording, activeFileName.c_str(),
                static_cast<unsigned long>(frameSequence), LittleFS.usedBytes(),
                LittleFS.totalBytes(), static_cast<unsigned long>(readErrors));
}

void handleCommand(String command) {
  command.trim();
  if (command == "LIST") {
    listRecordings();
  } else if (command == "STATUS") {
    printStatus();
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

void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial.setTimeout(50);
  delay(200);

  if (!mountFileSystemSafely()) {
    Serial.println("@FATAL,littlefs_mount_failed");
    return;
  }
  Serial.printf("@READY,used=%u,total=%u\n", LittleFS.usedBytes(),
                LittleFS.totalBytes());

  sensorReady = initializeSensor();
  if (!sensorReady) {
    Serial.println("@ERROR,sensor_not_ready");
    return;
  }
  startRecording();
}

void loop() {
  while (Serial.available()) {
    handleCommand(Serial.readStringUntil('\n'));
  }

  if (!recording) {
    delay(10);
    return;
  }

  if (mlx.getFrame(temperatures) != 0) {
    ++readErrors;
    delay(2);
    return;
  }
  if (encodeFrame()) {
    writeFrame();
  }
  delay(1);
}
