#include <Arduino.h>
#include <ESPmDNS.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_http_server.h>
#include <esp_random.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "secrets.h"

// Verified hardware pinout from LunaGunwoo/chang_gong
// DRV8833 DC Motor Driver
constexpr uint8_t AIN1_PIN = 25;
constexpr uint8_t AIN2_PIN = 26;
constexpr uint8_t STBY_PIN = 33;
constexpr uint8_t MOTOR_CHANNEL = 0;
constexpr uint32_t MOTOR_PWM_HZ = 20000;
constexpr uint32_t WAKE_MS = 2;
constexpr int MIN_THROTTLE_PCT = 70;
constexpr int MAX_THROTTLE_PCT = 100;
constexpr uint32_t DIRECTION_CHANGE_DELAY_MS = 500;
constexpr uint32_t ACTUATOR_TICK_MS = 20;
constexpr float MOTOR_SOFT_STEP_PCT = 5.0f;
constexpr int SERVO_MAX_STEP_US = 18;

// MG996R Steering Servo (+1.0 = port/left 1150us, 0.0 = center 1500us, -1.0 = starboard/right 1850us)
constexpr uint8_t SERVO_PIN = 27;
constexpr uint8_t SERVO_CHANNEL = 8;
constexpr uint32_t SERVO_HZ = 50;
constexpr uint32_t SERVO_BITS = 16;
constexpr int SERVO_CENTER_US = 1500;
constexpr int STEER_LEFT_US = 1150;
constexpr int STEER_RIGHT_US = 1850;

// 9-Axis IMU (MPU-9250/9255/6500 + AK8963) on I2C
constexpr uint8_t SDA_PIN = 21;
constexpr uint8_t SCL_PIN = 22;
constexpr uint8_t IMU_ADDRESS = 0x68;
constexpr uint8_t MAG_ADDRESS = 0x0C;
constexpr uint32_t I2C_HZ = 100000;
constexpr uint32_t IMU_SAMPLE_MS = 10;
constexpr uint32_t IMU_MAX_AGE_MS = 300;
constexpr uint32_t IMU_RETRY_MS = 2000;
constexpr float GRAVITY_MPS2 = 9.80665f;

// VisionBoat API v0.3.0 control contract
constexpr uint32_t WATCHDOG_MS = 500;
constexpr char HOSTNAME[] = "esp32-boat";
constexpr uint8_t STATUS_LED_PIN = 2;

struct ControlState {
  char state[12] = "stopped";      // "stopped" | "armed" | "fault"
  char stopReason[24] = "boot";    // "boot" | "requested" | "watchdog_timeout" | "wifi_lost" | "fault" | ""
  char sessionId[33] = "";         // 32 lowercase hex chars when armed
  bool hasSeq = false;
  uint32_t lastSeq = 0;
  float steering = 0.0f;           // -1.0 .. +1.0
  int throttlePct = 0;             // -100 .. +100
  uint32_t deadlineMs = 0;
  int lastDir = 0;                 // -1, 0, +1
  bool hasNeutralSince = true;
  uint32_t neutralSinceMs = 0;
};

struct ImuSnapshot {
  bool motionValid = false;
  bool motionInit = false;
  uint32_t motionSampleMs = 0;
  float accel[3] = {0.0f, 0.0f, 0.0f};
  float gyro[3] = {0.0f, 0.0f, 0.0f};
  bool magValid = false;
  bool magInit = false;
  uint32_t magSampleMs = 0;
  float mag[3] = {0.0f, 0.0f, 0.0f};
  uint8_t magAdj[3] = {128, 128, 128};
};

portMUX_TYPE gLock = portMUX_INITIALIZER_UNLOCKED;
ControlState gCtrl;
ImuSnapshot gImu;

// Hardware actuator state (written exclusively by loop())
uint8_t gMotorPin = 0;
bool gStbyOn = false;
int gAppliedDuty = -1;
float gAppliedPct = 0.0f;
uint32_t gWakeAtMs = 0;
bool gServoReady = false;
int gAppliedPulseUs = -1;
float gCurrentPulseUs = static_cast<float>(SERVO_CENTER_US);
uint32_t gLastActuatorTickMs = 0;
bool gWireReady = false;
uint32_t gLastImuProbeMs = 0;
uint32_t gLastImuSampleMs = 0;
bool gWifiWasUp = false;
bool gMdnsReady = false;
uint32_t gLastWifiAttemptMs = 0;

static uint8_t pctToDuty(int absPct) {
  if (absPct <= 0) return 0;
  if (absPct >= 100) return 255;
  return static_cast<uint8_t>((255u * static_cast<uint32_t>(absPct) + 50u) / 100u);
}

static int steeringToPulseUs(float steering) {
  if (steering > 1.0f) steering = 1.0f;
  if (steering < -1.0f) steering = -1.0f;
  // +1.0 (port/left) -> STEER_LEFT_US (1150), -1.0 (starboard/right) -> STEER_RIGHT_US (1850)
  const float span = steering >= 0.0f
                         ? static_cast<float>(STEER_LEFT_US - SERVO_CENTER_US)
                         : static_cast<float>(SERVO_CENTER_US - STEER_RIGHT_US);
  const float pulse = static_cast<float>(SERVO_CENTER_US) + steering * span;
  int us = static_cast<int>(lroundf(pulse));
  if (us < 1000) us = 1000;
  if (us > 2000) us = 2000;
  return us;
}

static bool disableDriveHw() {
  const bool wasRunning = gStbyOn || gAppliedDuty > 0;
  digitalWrite(STBY_PIN, LOW);
  bool ok = true;
  if (gMotorPin) {
    ok = ledcWrite(gMotorPin, 0);
  }
  gStbyOn = false;
  gAppliedDuty = 0;
  gAppliedPct = 0.0f;
  if (wasRunning) {
    Serial.printf("DRIVE pin=%u stby=0 pct=0 duty=0\n", gMotorPin);
  }
  return ok;
}

static void latchFault(const char *detail) {
  disableDriveHw();
  if (gServoReady) {
    ledcDetach(SERVO_PIN);
    gServoReady = false;
  }
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);
  gAppliedPulseUs = -1;
  portENTER_CRITICAL(&gLock);
  strcpy(gCtrl.state, "fault");
  strcpy(gCtrl.stopReason, "fault");
  gCtrl.sessionId[0] = '\0';
  gCtrl.hasSeq = false;
  gCtrl.lastSeq = 0;
  gCtrl.steering = 0.0f;
  gCtrl.throttlePct = 0;
  gCtrl.hasNeutralSince = true;
  gCtrl.neutralSinceMs = millis();
  portEXIT_CRITICAL(&gLock);
  Serial.printf("PWM FAULT: %s\n", detail);
}

static void haltLocked(const char *reason, uint32_t now) {
  if (strcmp(gCtrl.state, "fault") == 0) return;
  const bool wasNonZero = gCtrl.throttlePct != 0;
  strcpy(gCtrl.state, "stopped");
  strcpy(gCtrl.stopReason, reason);
  gCtrl.sessionId[0] = '\0';
  gCtrl.hasSeq = false;
  gCtrl.lastSeq = 0;
  gCtrl.steering = 0.0f;
  gCtrl.throttlePct = 0;
  gCtrl.deadlineMs = 0;
  if (wasNonZero || !gCtrl.hasNeutralSince) {
    gCtrl.hasNeutralSince = true;
    gCtrl.neutralSinceMs = now;
  }
}

static bool applyMotorHw(int throttlePct, uint32_t now, bool tick) {
  if (throttlePct == 0) {
    return disableDriveHw();
  }
  const uint8_t pin = throttlePct > 0 ? AIN1_PIN : AIN2_PIN;
  if (!gStbyOn || gMotorPin != pin) {
    if (!disableDriveHw()) return false;
    if (gMotorPin != pin) {
      if (gMotorPin && !ledcDetach(gMotorPin)) return false;
      const uint8_t inactive = (pin == AIN1_PIN) ? AIN2_PIN : AIN1_PIN;
      pinMode(inactive, OUTPUT);
      digitalWrite(inactive, LOW);
      gMotorPin = 0;
      if (!ledcAttachChannel(pin, MOTOR_PWM_HZ, 8, MOTOR_CHANNEL)) return false;
      gMotorPin = pin;
    }
    if (!ledcWrite(gMotorPin, 0)) return false;
    digitalWrite(STBY_PIN, HIGH);
    gStbyOn = true;
    gAppliedDuty = 0;
    gAppliedPct = 0.0f;
    gWakeAtMs = now;
    return true;
  }
  if (now - gWakeAtMs < WAKE_MS) return true;
  if (tick || gAppliedDuty == 0) {
    const float target = static_cast<float>(throttlePct);
    if (gAppliedPct == 0.0f) {
      const float firstStep = target > 0.0f ? 30.0f : -30.0f;
      gAppliedPct = (fabsf(target) < 30.0f) ? target : firstStep;
    } else if (gAppliedPct < target) {
      gAppliedPct += MOTOR_SOFT_STEP_PCT;
      if (gAppliedPct > target) gAppliedPct = target;
    } else if (gAppliedPct > target) {
      gAppliedPct -= MOTOR_SOFT_STEP_PCT;
      if (gAppliedPct < target) gAppliedPct = target;
    }
  }
  const int roundedPct = static_cast<int>(lroundf(gAppliedPct));
  const int duty = pctToDuty(abs(roundedPct));
  if (gAppliedDuty != duty) {
    if (!ledcWrite(gMotorPin, duty)) return false;
    gAppliedDuty = duty;
    Serial.printf("DRIVE pin=%u stby=%d pct=%d (target=%d) duty=%d\n", gMotorPin, gStbyOn ? 1 : 0, roundedPct, throttlePct, duty);
  }
  return true;
}

static bool applyServoHw(bool armed, float steering, bool tick) {
  if (!armed) {
    if (gServoReady) {
      const int centerUs = SERVO_CENTER_US;
      gCurrentPulseUs = static_cast<float>(centerUs);
      const uint32_t duty =
          (static_cast<uint64_t>(centerUs) * SERVO_HZ * (1UL << SERVO_BITS) + 500000ULL) / 1000000ULL;
      ledcWrite(SERVO_PIN, duty);
      if (gAppliedPulseUs != centerUs) {
        gAppliedPulseUs = centerUs;
        Serial.printf("SERVO pulse=%dus\n", centerUs);
      }
    }
    return true;
  }
  if (!gServoReady) {
    gServoReady = ledcAttachChannel(SERVO_PIN, SERVO_HZ, SERVO_BITS, SERVO_CHANNEL);
    if (!gServoReady) return false;
    gCurrentPulseUs = static_cast<float>(SERVO_CENTER_US);
    gAppliedPulseUs = -1;
  }
  const float targetUs = static_cast<float>(steeringToPulseUs(steering));
  if (tick || gAppliedPulseUs < 0) {
    if (gAppliedPulseUs < 0) {
      gCurrentPulseUs = static_cast<float>(SERVO_CENTER_US);
    } else {
      const float diff = targetUs - gCurrentPulseUs;
      if (fabsf(diff) <= static_cast<float>(SERVO_MAX_STEP_US)) {
        gCurrentPulseUs = targetUs;
      } else {
        gCurrentPulseUs += (diff > 0.0f ? 1.0f : -1.0f) * static_cast<float>(SERVO_MAX_STEP_US);
      }
    }
  }
  const int pulseUs = static_cast<int>(lroundf(gCurrentPulseUs));
  if (gAppliedPulseUs != pulseUs) {
    const uint32_t duty =
        (static_cast<uint64_t>(pulseUs) * SERVO_HZ * (1UL << SERVO_BITS) + 500000ULL) / 1000000ULL;
    if (!ledcWrite(SERVO_PIN, duty)) return false;
    gAppliedPulseUs = pulseUs;
    Serial.printf("SERVO pulse=%dus\n", pulseUs);
  }
  return true;
}

// --- I2C 9-Axis IMU (MPU-9250/9255/6500 + AK8963) ---
static int16_t bigEndian16(uint8_t hi, uint8_t lo) {
  return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
}
static int16_t littleEndian16(uint8_t lo, uint8_t hi) {
  return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
}

static bool i2cRead(uint8_t addr, uint8_t reg, uint8_t *buf, size_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, len, true) != len) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (size_t i = 0; i < len; ++i) buf[i] = Wire.read();
  return true;
}

static bool i2cWrite(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

static bool initMotionSensor() {
  if (gWireReady) Wire.end();
  gWireReady = Wire.begin(SDA_PIN, SCL_PIN, I2C_HZ);
  Wire.setTimeOut(30);
  if (!gWireReady) return false;
  uint8_t who = 0;
  if (!i2cRead(IMU_ADDRESS, 0x75, &who, 1)) return false;
  if (who != 0x71 && who != 0x73 && who != 0x70) return false;
  if (!i2cWrite(IMU_ADDRESS, 0x6B, 0x80)) return false;
  delay(50);
  if (!i2cWrite(IMU_ADDRESS, 0x6B, 0x01)) return false;
  delay(10);
  const uint8_t regs[][2] = {
      {0x6C, 0x00}, {0x1A, 0x03}, {0x19, 0x09}, {0x1B, 0x00}, {0x1C, 0x00},
      {0x1D, 0x03}, {0x6A, 0x00}, {0x37, 0x22}, {0x38, 0x01},
  };
  for (const auto &r : regs) {
    if (!i2cWrite(IMU_ADDRESS, r[0], r[1])) return false;
  }
  return true;
}

static bool initCompassSensor(uint8_t adjOut[3]) {
  uint8_t who = 0;
  if (!i2cRead(MAG_ADDRESS, 0x00, &who, 1) || who != 0x48) return false;
  if (!i2cWrite(MAG_ADDRESS, 0x0B, 0x01)) return false;
  delay(1);
  if (!i2cWrite(MAG_ADDRESS, 0x0A, 0x00)) return false;
  delay(1);
  if (!i2cWrite(MAG_ADDRESS, 0x0A, 0x0F)) return false;
  delay(1);
  bool okAdj = i2cRead(MAG_ADDRESS, 0x10, adjOut, 3);
  bool okOff = i2cWrite(MAG_ADDRESS, 0x0A, 0x00);
  delay(1);
  if (!okAdj || !okOff) return false;
  if (!i2cWrite(MAG_ADDRESS, 0x0A, 0x16)) return false;
  delay(1);
  return true;
}

static void pollImu(uint32_t now) {
  if (!gImu.motionInit) {
    if (now - gLastImuProbeMs < IMU_RETRY_MS) return;
    gLastImuProbeMs = now;
    if (initMotionSensor()) {
      uint8_t adj[3] = {128, 128, 128};
      bool magOk = initCompassSensor(adj);
      portENTER_CRITICAL(&gLock);
      gImu.motionInit = true;
      gImu.motionValid = false;
      gImu.magInit = magOk;
      gImu.magValid = false;
      memcpy(gImu.magAdj, adj, 3);
      portEXIT_CRITICAL(&gLock);
      Serial.printf("IMU initialized (mag=%s)\n", magOk ? "ok" : "none");
    }
    return;
  }

  if (now - gLastImuSampleMs < IMU_SAMPLE_MS) return;
  gLastImuSampleMs = now;

  uint8_t raw[15];
  if (!i2cRead(IMU_ADDRESS, 0x3A, raw, sizeof(raw))) {
    portENTER_CRITICAL(&gLock);
    gImu.motionInit = false;
    gImu.motionValid = false;
    gImu.magInit = false;
    gImu.magValid = false;
    portEXIT_CRITICAL(&gLock);
    return;
  }
  if (raw[0] & 0x01) {
    float a[3], g[3];
    for (int i = 0; i < 3; ++i) {
      a[i] = (bigEndian16(raw[1 + 2 * i], raw[2 + 2 * i]) / 16384.0f) * GRAVITY_MPS2;
      g[i] = bigEndian16(raw[9 + 2 * i], raw[10 + 2 * i]) / 131.0f;
    }
    portENTER_CRITICAL(&gLock);
    memcpy(gImu.accel, a, sizeof(a));
    memcpy(gImu.gyro, g, sizeof(g));
    gImu.motionSampleMs = now;
    gImu.motionValid = true;
    portEXIT_CRITICAL(&gLock);
  }

  if (gImu.magInit) {
    uint8_t st1 = 0;
    if (!i2cRead(MAG_ADDRESS, 0x02, &st1, 1)) {
      portENTER_CRITICAL(&gLock);
      gImu.magInit = false;
      gImu.magValid = false;
      portEXIT_CRITICAL(&gLock);
    } else if (st1 & 0x01) {
      uint8_t mraw[7];
      if (i2cRead(MAG_ADDRESS, 0x03, mraw, sizeof(mraw)) && !(mraw[6] & 0x08)) {
        float m[3];
        for (int i = 0; i < 3; ++i) {
          int16_t v = littleEndian16(mraw[2 * i], mraw[1 + 2 * i]);
          m[i] = v * 0.15f * (1.0f + (static_cast<int>(gImu.magAdj[i]) - 128) / 256.0f);
        }
        portENTER_CRITICAL(&gLock);
        memcpy(gImu.mag, m, sizeof(m));
        gImu.magSampleMs = now;
        gImu.magValid = true;
        portEXIT_CRITICAL(&gLock);
      }
    }
  }
}

// --- HTTP helpers & strict v0.3.0 JSON handlers ---
static esp_err_t sendJson(httpd_req_t *req, const char *status, const char *json) {
  httpd_resp_set_status(req, status);
  httpd_resp_set_type(req, "application/json; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_sendstr(req, json);
}

static esp_err_t sendApiError(httpd_req_t *req, const char *status, const char *code) {
  char buf[96];
  snprintf(buf, sizeof(buf), "{\"code\":\"%s\"}", code);
  return sendJson(req, status, buf);
}

static bool checkBearerAuth(httpd_req_t *req) {
  char auth[128];
  if (httpd_req_get_hdr_value_str(req, "Authorization", auth, sizeof(auth)) != ESP_OK) return false;
  char expected[128];
  snprintf(expected, sizeof(expected), "Bearer %s", BOAT_API_KEY);
  return strcmp(auth, expected) == 0;
}

static bool readBody(httpd_req_t *req, char *buf, size_t maxLen) {
  if (req->content_len < 0 || static_cast<size_t>(req->content_len) >= maxLen) return false;
  int received = 0;
  while (received < req->content_len) {
    int n = httpd_req_recv(req, buf + received, req->content_len - received);
    if (n <= 0) return false;
    received += n;
  }
  buf[received] = '\0';
  return true;
}

static bool isEmptyJsonObject(const char *s) {
  while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') ++s;
  if (*s == '\0') return true;
  if (*s != '{') return false;
  ++s;
  while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') ++s;
  if (*s != '}') return false;
  ++s;
  while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') ++s;
  return *s == '\0';
}

static const char *findJsonValue(const char *json, const char *key) {
  char pat[40];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char *p = strstr(json, pat);
  if (!p) return nullptr;
  p += strlen(pat);
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') ++p;
  if (*p != ':') return nullptr;
  ++p;
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') ++p;
  return p;
}

static bool jsonDelimiter(char c) {
  return c == ',' || c == '}' || c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

static bool parseControlPayload(const char *body, char sessionOut[33], uint32_t &seqOut,
                                float &steerOut, char steerTokenOut[32], int &throttleOut) {
  const char *ps = findJsonValue(body, "session_id");
  if (!ps || *ps != '"') return false;
  ++ps;
  for (int i = 0; i < 32; ++i) {
    char c = ps[i];
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    sessionOut[i] = c;
  }
  if (ps[32] != '"') return false;
  sessionOut[32] = '\0';

  const char *pq = findJsonValue(body, "seq");
  if (!pq || *pq == '-') return false;
  char *end = nullptr;
  unsigned long seqVal = strtoul(pq, &end, 10);
  if (end == pq || !jsonDelimiter(*end) || seqVal < 1 || seqVal > 4294967295UL) return false;
  seqOut = static_cast<uint32_t>(seqVal);

  const char *pt = findJsonValue(body, "throttle_pct");
  if (!pt) return false;
  long thVal = strtol(pt, &end, 10);
  if (end == pt || !jsonDelimiter(*end) || thVal < -100 || thVal > 100) return false;
  throttleOut = static_cast<int>(thVal);

  const char *pr = findJsonValue(body, "steering");
  if (!pr) return false;
  double stVal = strtod(pr, &end);
  if (end == pr || !jsonDelimiter(*end) || !isfinite(stVal) || stVal < -1.0 || stVal > 1.0) return false;
  size_t tokLen = static_cast<size_t>(end - pr);
  if (tokLen == 0 || tokLen >= 32) return false;
  memcpy(steerTokenOut, pr, tokLen);
  steerTokenOut[tokLen] = '\0';
  steerOut = static_cast<float>(stVal);
  return true;
}

static esp_err_t handleRoot(httpd_req_t *req) {
  ControlState snap;
  ImuSnapshot imu;
  portENTER_CRITICAL(&gLock);
  snap = gCtrl;
  imu = gImu;
  portEXIT_CRITICAL(&gLock);
  char html[512];
  snprintf(html, sizeof(html),
           "<!doctype html><meta charset=utf-8><title>VisionBoat ESP32 v0.3</title>"
           "<h2>VisionBoat ESP32 API v0.3.0</h2>"
           "<p>IP: %s | RSSI: %ld dBm | State: <b>%s</b> | Reason: %s</p>"
           "<p>Throttle: %d%% | Steering: %.2f | IMU: %s (Mag: %s)</p>"
           "<p>Control via VisionBoat Dashboard (Bearer Auth on /v1/*)</p>",
           WiFi.localIP().toString().c_str(), static_cast<long>(WiFi.RSSI()), snap.state,
           snap.stopReason[0] ? snap.stopReason : "none", snap.throttlePct, snap.steering,
           imu.motionValid ? "OK" : "NONE", imu.magValid ? "OK" : "NONE");
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_sendstr(req, html);
}

static esp_err_t handleStatus(httpd_req_t *req) {
  if (!checkBearerAuth(req)) return sendApiError(req, "401 Unauthorized", "unauthorized");
  const uint32_t now = millis();
  ControlState snap;
  ImuSnapshot imu;
  portENTER_CRITICAL(&gLock);
  if (strcmp(gCtrl.state, "armed") == 0 && static_cast<int32_t>(now - gCtrl.deadlineMs) >= 0) {
    haltLocked("watchdog_timeout", now);
  }
  snap = gCtrl;
  imu = gImu;
  portEXIT_CRITICAL(&gLock);

  char stopField[32];
  if (strcmp(snap.state, "armed") == 0 || snap.stopReason[0] == '\0') {
    strcpy(stopField, "null");
  } else {
    snprintf(stopField, sizeof(stopField), "\"%s\"", snap.stopReason);
  }

  char seqField[24];
  if (snap.hasSeq) snprintf(seqField, sizeof(seqField), "%lu", static_cast<unsigned long>(snap.lastSeq));
  else strcpy(seqField, "null");

  char outField[96];
  if (strcmp(snap.state, "fault") == 0) {
    strcpy(outField, "null");
  } else {
    snprintf(outField, sizeof(outField), "{\"steering\":%.4f,\"throttle_pct\":%d}", snap.steering,
             snap.throttlePct);
  }

  char imuField[384];
  const uint32_t motionAge = now - imu.motionSampleMs;
  if (imu.motionValid && motionAge <= IMU_MAX_AGE_MS) {
    const uint32_t magAge = now - imu.magSampleMs;
    if (imu.magValid && magAge <= IMU_MAX_AGE_MS) {
      snprintf(imuField, sizeof(imuField),
               "{\"sample_age_ms\":%lu,"
               "\"accel_mps2\":{\"x\":%.4f,\"y\":%.4f,\"z\":%.4f},"
               "\"gyro_dps\":{\"x\":%.4f,\"y\":%.4f,\"z\":%.4f},"
               "\"mag_ut\":{\"x\":%.3f,\"y\":%.3f,\"z\":%.3f},"
               "\"mag_sample_age_ms\":%lu}",
               static_cast<unsigned long>(motionAge), imu.accel[0], imu.accel[1], imu.accel[2],
               imu.gyro[0], imu.gyro[1], imu.gyro[2], imu.mag[0], imu.mag[1], imu.mag[2],
               static_cast<unsigned long>(magAge));
    } else {
      snprintf(imuField, sizeof(imuField),
               "{\"sample_age_ms\":%lu,"
               "\"accel_mps2\":{\"x\":%.4f,\"y\":%.4f,\"z\":%.4f},"
               "\"gyro_dps\":{\"x\":%.4f,\"y\":%.4f,\"z\":%.4f}}",
               static_cast<unsigned long>(motionAge), imu.accel[0], imu.accel[1], imu.accel[2],
               imu.gyro[0], imu.gyro[1], imu.gyro[2]);
    }
  } else {
    strcpy(imuField, "null");
  }

  char json[900];
  snprintf(json, sizeof(json),
           "{\"api_version\":\"0.3.0\",\"state\":\"%s\",\"stop_reason\":%s,"
           "\"uptime_ms\":%lu,\"last_seq\":%s,\"output\":%s,"
           "\"limits\":{\"min_throttle_pct\":%d,\"max_throttle_pct\":%d,\"watchdog_ms\":%lu,"
           "\"reverse_supported\":true,\"min_reverse_throttle_pct\":%d,\"max_reverse_throttle_pct\":%d,"
           "\"direction_change_delay_ms\":%lu},\"imu\":%s}",
           snap.state, stopField, static_cast<unsigned long>(now), seqField, outField,
           MIN_THROTTLE_PCT, MAX_THROTTLE_PCT, static_cast<unsigned long>(WATCHDOG_MS),
           MIN_THROTTLE_PCT, MAX_THROTTLE_PCT, static_cast<unsigned long>(DIRECTION_CHANGE_DELAY_MS),
           imuField);
  return sendJson(req, "200 OK", json);
}

static esp_err_t handleArm(httpd_req_t *req) {
  if (!checkBearerAuth(req)) return sendApiError(req, "401 Unauthorized", "unauthorized");
  char body[64];
  if (!readBody(req, body, sizeof(body)) || !isEmptyJsonObject(body)) {
    return sendApiError(req, "400 Bad Request", "invalid_command");
  }
  const uint32_t now = millis();
  char newSession[33];
  for (int i = 0; i < 4; ++i) {
    uint32_t r = esp_random();
    snprintf(newSession + i * 8, 9, "%08lx", static_cast<unsigned long>(r));
  }
  newSession[32] = '\0';

  int err = 0;  // 0=ok, 409=already_armed, 503=fault
  portENTER_CRITICAL(&gLock);
  if (strcmp(gCtrl.state, "armed") == 0 && static_cast<int32_t>(now - gCtrl.deadlineMs) >= 0) {
    haltLocked("watchdog_timeout", now);
  }
  if (strcmp(gCtrl.state, "fault") == 0) {
    err = 503;
  } else if (strcmp(gCtrl.state, "armed") == 0) {
    err = 409;
  } else {
    strcpy(gCtrl.state, "armed");
    gCtrl.stopReason[0] = '\0';
    strcpy(gCtrl.sessionId, newSession);
    gCtrl.hasSeq = false;
    gCtrl.lastSeq = 0;
    gCtrl.steering = 0.0f;
    gCtrl.throttlePct = 0;
    gCtrl.deadlineMs = now + WATCHDOG_MS;
  }
  portEXIT_CRITICAL(&gLock);

  if (err == 503) return sendApiError(req, "503 Service Unavailable", "fault");
  if (err == 409) return sendApiError(req, "409 Conflict", "already_armed");

  char json[96];
  snprintf(json, sizeof(json), "{\"session_id\":\"%s\",\"watchdog_ms\":%lu}", newSession,
           static_cast<unsigned long>(WATCHDOG_MS));
  return sendJson(req, "200 OK", json);
}

static esp_err_t handleControl(httpd_req_t *req) {
  if (!checkBearerAuth(req)) return sendApiError(req, "401 Unauthorized", "unauthorized");
  char body[256];
  char sessionId[33];
  char steerToken[32];
  uint32_t seq = 0;
  float steering = 0.0f;
  int throttle = 0;
  if (!readBody(req, body, sizeof(body)) ||
      !parseControlPayload(body, sessionId, seq, steering, steerToken, throttle)) {
    return sendApiError(req, "400 Bad Request", "invalid_command");
  }
  if ((throttle > 0 && (throttle < MIN_THROTTLE_PCT || throttle > MAX_THROTTLE_PCT)) ||
      (throttle < 0 && (-throttle < MIN_THROTTLE_PCT || -throttle > MAX_THROTTLE_PCT))) {
    return sendApiError(req, "400 Bad Request", "invalid_command");
  }

  const uint32_t now = millis();
  const char *errStatus = nullptr;
  const char *errCode = nullptr;

  portENTER_CRITICAL(&gLock);
  if (strcmp(gCtrl.state, "armed") == 0 && static_cast<int32_t>(now - gCtrl.deadlineMs) >= 0) {
    haltLocked("watchdog_timeout", now);
  }
  if (strcmp(gCtrl.state, "fault") == 0) {
    errStatus = "503 Service Unavailable";
    errCode = "fault";
  } else if (strcmp(gCtrl.state, "armed") != 0 || strcmp(sessionId, gCtrl.sessionId) != 0) {
    errStatus = "409 Conflict";
    errCode = "invalid_session";
  } else if (gCtrl.hasSeq && seq <= gCtrl.lastSeq) {
    errStatus = "409 Conflict";
    errCode = "stale_seq";
  } else {
    const int dir = (throttle > 0) - (throttle < 0);
    if (dir != 0 && gCtrl.lastDir != 0 && dir != gCtrl.lastDir) {
      if (gCtrl.throttlePct != 0 || !gCtrl.hasNeutralSince ||
          (now - gCtrl.neutralSinceMs) < DIRECTION_CHANGE_DELAY_MS) {
        errStatus = "409 Conflict";
        errCode = "direction_change_requires_neutral";
      }
    }
    if (!errCode) {
      if (throttle != 0) {
        gCtrl.lastDir = dir;
        gCtrl.hasNeutralSince = false;
      } else if (gCtrl.throttlePct != 0 || !gCtrl.hasNeutralSince) {
        gCtrl.hasNeutralSince = true;
        gCtrl.neutralSinceMs = now;
      }
      gCtrl.hasSeq = true;
      gCtrl.lastSeq = seq;
      gCtrl.steering = steering;
      gCtrl.throttlePct = throttle;
      gCtrl.deadlineMs = now + WATCHDOG_MS;
    }
  }
  portEXIT_CRITICAL(&gLock);

  if (errCode) return sendApiError(req, errStatus, errCode);

  char json[128];
  snprintf(json, sizeof(json), "{\"seq\":%lu,\"output\":{\"steering\":%s,\"throttle_pct\":%d}}",
           static_cast<unsigned long>(seq), steerToken, throttle);
  return sendJson(req, "200 OK", json);
}

static esp_err_t handleStop(httpd_req_t *req) {
  if (!checkBearerAuth(req)) return sendApiError(req, "401 Unauthorized", "unauthorized");
  char body[64];
  if (!readBody(req, body, sizeof(body)) || !isEmptyJsonObject(body)) {
    return sendApiError(req, "400 Bad Request", "invalid_command");
  }
  const uint32_t now = millis();
  portENTER_CRITICAL(&gLock);
  if (strcmp(gCtrl.state, "armed") == 0) {
    haltLocked("requested", now);
  }
  portEXIT_CRITICAL(&gLock);
  httpd_resp_set_status(req, "204 No Content");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, nullptr, 0);
}

static bool startServer() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.recv_wait_timeout = 1;
  cfg.send_wait_timeout = 1;
  cfg.lru_purge_enable = true;
  httpd_handle_t server = nullptr;
  if (httpd_start(&server, &cfg) != ESP_OK) return false;
  const httpd_uri_t routes[] = {
      {"/", HTTP_GET, handleRoot, nullptr},
      {"/v1/status", HTTP_GET, handleStatus, nullptr},
      {"/v1/arm", HTTP_POST, handleArm, nullptr},
      {"/v1/control", HTTP_POST, handleControl, nullptr},
      {"/v1/stop", HTTP_POST, handleStop, nullptr},
  };
  for (const auto &r : routes) {
    if (httpd_register_uri_handler(server, &r) != ESP_OK) {
      httpd_stop(server);
      return false;
    }
  }
  return true;
}

void setup() {
  for (uint8_t pin : {STBY_PIN, AIN1_PIN, AIN2_PIN, SERVO_PIN, STATUS_LED_PIN}) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  Serial.begin(115200);
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.setHostname(HOSTNAME);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  gLastWifiAttemptMs = millis();
  if (!startServer()) {
    latchFault("http server start failed");
    return;
  }
  Serial.println("VisionBoat ESP32 v0.3.0: waiting for Wi-Fi; motor disabled");
}

void loop() {
  const uint32_t now = millis();
  const bool wifiUp = WiFi.status() == WL_CONNECTED;

  ControlState snap;
  portENTER_CRITICAL(&gLock);
  if (!wifiUp && strcmp(gCtrl.state, "armed") == 0) {
    haltLocked("wifi_lost", now);
  }
  if (strcmp(gCtrl.state, "armed") == 0 && static_cast<int32_t>(now - gCtrl.deadlineMs) >= 0) {
    haltLocked("watchdog_timeout", now);
  }
  snap = gCtrl;
  portEXIT_CRITICAL(&gLock);

  const bool armed = strcmp(snap.state, "armed") == 0;
  const bool actuatorTick = (now - gLastActuatorTickMs >= ACTUATOR_TICK_MS);
  if (actuatorTick) {
    gLastActuatorTickMs = now;
  }
  if (strcmp(snap.state, "fault") != 0) {
    if (!applyServoHw(armed, armed ? snap.steering : 0.0f, actuatorTick)) {
      latchFault("servo PWM write");
    } else if (!applyMotorHw(armed ? snap.throttlePct : 0, now, actuatorTick)) {
      latchFault("motor PWM write");
    }
  }

  pollImu(now);
  digitalWrite(STATUS_LED_PIN, wifiUp ? HIGH : (((now / 250) % 2) ? HIGH : LOW));

  if (wifiUp && !gWifiWasUp) {
    if (!gMdnsReady) gMdnsReady = MDNS.begin(HOSTNAME);
    Serial.printf("READY http://%s/v1/status %s\n", WiFi.localIP().toString().c_str(),
                  gMdnsReady ? "http://esp32-boat.local/v1/status" : "");
  } else if (!wifiUp && now - gLastWifiAttemptMs >= 5000) {
    gLastWifiAttemptMs = now;
    Serial.printf("Wi-Fi status=%d; retrying %s\n", static_cast<int>(WiFi.status()), WIFI_SSID);
    WiFi.reconnect();
  }
  gWifiWasUp = wifiUp;
  delay(2);
}
