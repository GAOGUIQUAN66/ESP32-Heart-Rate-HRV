/*
 * ESP32 DevKit V3 + MAX30102: WiFi upload HR/HRV to server
 * Requires: ArduinoJson v6.x (Library Manager: ArduinoJson by Benoit Blanchon)
 * Local: MAX30105 / heartRate (same as SparkFun MAX3010x)
 * I2C: SDA=GPIO21, SCL=GPIO22
 * Serial: 115200 baud — set Serial Monitor to 115200 or output will look garbled
 */

// ============ 头文件 ============
#include <WiFi.h>
#include <HTTPClient.h>
#include <Wire.h>
#include <time.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <ArduinoJson.h>

#include "MAX30105.h"
#include "heartRate.h"
#include "GSRSensor.h"
#include "KeyLedController.h"

// ============ 宏定义 ============
#define SERIAL_BAUD           115200

#define I2C_SDA               21
#define I2C_SCL               22

// WiFi 热点
#define WIFI_SSID             "another_me"
#define WIFI_PASSWORD         "12345678"

// 服务器：ECS 公网 IP
#define SERVER_HOST           "120.26.231.128"
#define SERVER_PORT           8080
#define HEALTH_PATH           "/health/data"

#define DEVICE_ID             "another_me"

#define UPLOAD_INTERVAL_MS    30000
#define HTTP_TIMEOUT_MS       5000
#define WIFI_RETRY_MS         3000
#define NTP_GMT_OFFSET_SEC    (8 * 3600)
#define NTP_DAYLIGHT_OFFSET   0

#define NTP_SERVER_PRIMARY    "ntp.aliyun.com"
#define NTP_SERVER_SECONDARY  "ntp1.aliyun.com"

#define IR_FINGER_THRESHOLD   50000
#define RR_MIN_MS             300
#define RR_MAX_MS             2000
#define RR_BUFFER_LEN         64
#define BPM_AVG_WINDOW        8
#define RR_JUMP_MAX_MS        220
#define GSR_ANALOG_PIN        34
#define GSR_SAMPLE_COUNT      10
#define GSR_BUTTON_PIN        4
#define GSR_LED_PIN           2
#define GSR_SAMPLE_INTERVAL_MS 100
#define GSR_CAL_DURATION_MS   30000
#define GSR_CAL_WARMUP_MS     5000
#define GSR_CAL_TAIL_SAMPLES  120
#define GSR_MIN_VALID_ADC     50
#define GSR_MIN_CAL_SAMPLES   30
#define BUTTON_DEBOUNCE_MS    50

// ============ 全局变量 ============
MAX30105 particleSensor;
GSRSensor gsrSensor(GSR_ANALOG_PIN, GSR_SAMPLE_COUNT);
KeyLedController keyLed(GSR_BUTTON_PIN, GSR_LED_PIN, BUTTON_DEBOUNCE_MS);

long lastBeat = 0;
float beatsPerMinute = 0;
int beatAvg = 0;
float rates[BPM_AVG_WINDOW];
byte rateSpot = 0;
byte rateCount = 0;  // Number of valid BPM samples collected (max BPM_AVG_WINDOW)
float beatAvgFloat = 0.0f;

// RR 间期缓冲，用于 RMSSD（HRV，单位 ms）
uint16_t rrBuf[RR_BUFFER_LEN];
uint8_t rrCount = 0;

unsigned long lastUploadMs = 0;
unsigned long lastWifiAttemptMs = 0;
unsigned long lastNtpAttemptMs = 0;
bool ntpSynced = false;
int currentHrv = 0;  // Recalculated every second when enough RR samples are available
int currentGsr = 0;
int gsrBaseline = 0;
int gsrDelta = 0;

enum GSRState { GSR_IDLE, GSR_CALIBRATING, GSR_RUNNING };
GSRState gsrState = GSR_IDLE;
unsigned long calibrationStartTime = 0;
unsigned long lastGsrSampleMs = 0;
int gsrCalSamples[GSR_CAL_TAIL_SAMPLES];
int gsrCalCount = 0;
bool isCalibrated = false;

// ============ 功能函数声明 ============
bool connectWiFiBlocking();
void ensureWiFi();
void checkWifiJustConnected();
bool syncNtpTime();
void formatIso8601Local(char *buf, size_t len);
int computeHrvRmssdMs();
void pushRrInterval(long deltaMs);
bool postHealthJson(int heartRate, int hrv);
void processHeartSensor(long irValue);
void checkCalibrationButton();
void handleGSR();
int readGSRAverage();
int calculateMedian(int *arr, int len);
const char *getGsrStatus();

// ============ setup ============
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(200);
  Serial.println();
  Serial.println(F("--- ESP32 HR/HRV upload ---"));
  Serial.printf("GSR sensor init on GPIO %d\n", GSR_ANALOG_PIN);
  Serial.printf("GSR button GPIO %d, LED GPIO %d\n", GSR_BUTTON_PIN, GSR_LED_PIN);

  Wire.begin(I2C_SDA, I2C_SCL);

  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println(F("[ERROR] MAX30102 not found, check I2C wiring"));
    while (true) {
      delay(1000);
    }
  }

  particleSensor.setup();
  particleSensor.setPulseAmplitudeRed(0x0A);
  particleSensor.setPulseAmplitudeGreen(0);
  gsrSensor.begin();
  keyLed.begin();

  if (!connectWiFiBlocking()) {
    Serial.println(F("[INFO] WiFi failed first time, will retry in loop"));
  } else {
    Serial.print(F("Local IP: "));
    Serial.println(WiFi.localIP());
    if (syncNtpTime()) {
      ntpSynced = true;
      Serial.println(F("NTP synced (ntp.aliyun.com)"));
    } else {
      Serial.println(F("[WARN] NTP sync failed, uploads continue (bad timestamp)"));
    }
  }

  lastUploadMs = millis();
  Serial.println(F("Loop: sample + realtime HRV calc + upload every 30 s"));
}

// ============ loop ============
void loop() {
  static unsigned long lastHrvCalc = 0;

  ensureWiFi();
  checkWifiJustConnected();

  if (WiFi.status() == WL_CONNECTED && !ntpSynced) {
    unsigned long t = millis();
    if (t - lastNtpAttemptMs >= 10000) {
      lastNtpAttemptMs = t;
      if (syncNtpTime()) {
        ntpSynced = true;
        Serial.println(F("NTP sync OK"));
      }
    }
  }

  long irValue = particleSensor.getIR();
  gsrSensor.update();
  currentGsr = gsrSensor.getAverage();
  keyLed.update();
  checkCalibrationButton();
  handleGSR();
  processHeartSensor(irValue);

  // Recalculate HRV every second using accumulated RR intervals
  unsigned long now = millis();
  if (now - lastHrvCalc >= 1000) {
    lastHrvCalc = now;
    if (rrCount >= 8) {
      int hrvNew = computeHrvRmssdMs();
      // Filter out invalid zero values: keep previous valid HRV
      if (hrvNew > 0) {
        currentHrv = hrvNew;
      }
    }
  }

  if (WiFi.status() != WL_CONNECTED) {
    delay(10);
    return;
  }

  if (now - lastUploadMs >= UPLOAD_INTERVAL_MS) {
    bool hasValidData = (irValue > IR_FINGER_THRESHOLD) && (beatAvg > 0) && (currentHrv > 0);

    if (hasValidData) {
      lastUploadMs = now;
      if (!postHealthJson(beatAvg, currentHrv)) {
        // errors logged inside postHealthJson
      }
    }
  }

  delay(10);
}

// ============ 功能函数 ============

bool connectWiFiBlocking() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true);
  delay(100);
  Serial.printf("Connecting WiFi: %s\n", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  int tries = 0;
  while (WiFi.status() != WL_CONNECTED && tries < 40) {
    delay(500);
    Serial.print('.');
    tries++;
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print(F("WiFi connected, IP: "));
    Serial.println(WiFi.localIP());
    return true;
  }
  Serial.println(F("[ERROR] WiFi connection failed"));
  return false;
}

void ensureWiFi() {
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  unsigned long t = millis();
  if (t - lastWifiAttemptMs < WIFI_RETRY_MS) {
    return;
  }
  lastWifiAttemptMs = t;

  Serial.println(F("[WiFi] disconnected, reconnecting (non-blocking)..."));
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void checkWifiJustConnected() {
  static bool inited = false;
  static bool wasConnected = false;
  if (!inited) {
    wasConnected = (WiFi.status() == WL_CONNECTED);
    inited = true;
    return;
  }
  bool now = (WiFi.status() == WL_CONNECTED);
  if (now && !wasConnected) {
    Serial.print(F("[WiFi] connected, IP: "));
    Serial.println(WiFi.localIP());
    ntpSynced = false;
    lastNtpAttemptMs = 0;
  }
  wasConnected = now;
}

bool syncNtpTime() {
  if (WiFi.status() != WL_CONNECTED) {
    return false;
  }

  configTime(NTP_GMT_OFFSET_SEC, NTP_DAYLIGHT_OFFSET, NTP_SERVER_PRIMARY, NTP_SERVER_SECONDARY);

  struct tm timeinfo;
  for (int i = 0; i < 8; i++) {
    if (getLocalTime(&timeinfo, 500)) {
      return true;
    }
    delay(100);
  }
  return false;
}

void formatIso8601Local(char *buf, size_t len) {
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo)) {
    snprintf(buf, len, "1970-01-01T00:00:00");
    return;
  }
  strftime(buf, len, "%Y-%m-%dT%H:%M:%S", &timeinfo);
}

void pushRrInterval(long deltaMs) {
  if (deltaMs < RR_MIN_MS || deltaMs > RR_MAX_MS) {
    return;
  }

  // Reject sudden RR jumps caused by motion/noise spikes.
  if (rrCount > 0) {
    uint16_t prev = rrBuf[rrCount - 1];
    long jump = labs(deltaMs - (long)prev);
    if (jump > RR_JUMP_MAX_MS) {
      return;
    }
  }

  uint16_t v = (uint16_t)deltaMs;
  if (rrCount < RR_BUFFER_LEN) {
    rrBuf[rrCount++] = v;
  } else {
    for (uint8_t i = 1; i < RR_BUFFER_LEN; i++) {
      rrBuf[i - 1] = rrBuf[i];
    }
    rrBuf[RR_BUFFER_LEN - 1] = v;
  }
}

int computeHrvRmssdMs() {
  if (rrCount < 3) {
    return 0;
  }
  double sumSq = 0.0;
  for (uint8_t i = 1; i < rrCount; i++) {
    long d = (long)rrBuf[i] - (long)rrBuf[i - 1];
    sumSq += (double)d * (double)d;
  }
  double meanSq = sumSq / (double)(rrCount - 1);
  int rmssd = (int)sqrt(meanSq);
  if (rmssd < 0) {
    return 0;
  }
  if (rmssd > 9999) {
    return 9999;
  }
  return rmssd;
}

void processHeartSensor(long irValue) {
  if (checkForBeat(irValue)) {
    long delta = millis() - lastBeat;
    lastBeat = millis();

    beatsPerMinute = 60.0f / ((float)delta / 1000.0f);

    if (beatsPerMinute < 255.0f && beatsPerMinute > 20.0f) {
      pushRrInterval(delta);

      rates[rateSpot++] = beatsPerMinute;
      rateSpot %= BPM_AVG_WINDOW;
      if (rateCount < BPM_AVG_WINDOW) {
        rateCount++;
      }

      beatAvgFloat = 0.0f;
      for (byte x = 0; x < rateCount; x++) {
        beatAvgFloat += rates[x];
      }
      if (rateCount > 0) {
        beatAvgFloat /= rateCount;
        beatAvg = (int)lroundf(beatAvgFloat);
      }
    }
  }

  if (irValue > IR_FINGER_THRESHOLD) {
    Serial.print(F("BPM: "));
    Serial.print(beatsPerMinute);
    Serial.print(F(" | Avg BPM: "));
    Serial.print(beatAvgFloat, 1);
    Serial.print(F(" | HRV: "));
    Serial.print(currentHrv);
    Serial.print(F(" ms"));
    Serial.print(F(" | GSR Delta: "));
    Serial.print(gsrDelta);
    Serial.print(F(" | GSR ADC: "));
    Serial.print(currentGsr);
    Serial.print(F(" | Baseline: "));
    Serial.print(gsrBaseline);
    Serial.print(F(" | Status: "));
    Serial.println(getGsrStatus());
  }
}

void checkCalibrationButton() {
  if (!keyLed.wasPressed()) {
    return;
  }

  unsigned long now = millis();
  gsrState = GSR_CALIBRATING;
  calibrationStartTime = now;
  lastGsrSampleMs = 0;
  gsrCalCount = 0;
  gsrDelta = 0;
  gsrBaseline = 0;
  keyLed.setLed(true);
  Serial.println(F("[GSR] Calibration started (warmup + stable tail median)"));
}

void handleGSR() {
  unsigned long now = millis();
  if (now - lastGsrSampleMs < GSR_SAMPLE_INTERVAL_MS) {
    return;
  }
  lastGsrSampleMs = now;

  int gsrValue = readGSRAverage();

  if (gsrState == GSR_CALIBRATING) {
    unsigned long elapsed = now - calibrationStartTime;

    // Drop startup instability: only keep post-warmup valid ADC samples.
    if (elapsed >= GSR_CAL_WARMUP_MS && gsrValue >= GSR_MIN_VALID_ADC) {
      if (gsrCalCount < GSR_CAL_TAIL_SAMPLES) {
        gsrCalSamples[gsrCalCount++] = gsrValue;
      } else {
        // Keep only the latest stable tail window.
        for (int i = 1; i < GSR_CAL_TAIL_SAMPLES; i++) {
          gsrCalSamples[i - 1] = gsrCalSamples[i];
        }
        gsrCalSamples[GSR_CAL_TAIL_SAMPLES - 1] = gsrValue;
      }
    }

    bool timeoutReached = (now - calibrationStartTime >= GSR_CAL_DURATION_MS);
    if (timeoutReached) {
      if (gsrCalCount >= GSR_MIN_CAL_SAMPLES) {
        gsrBaseline = calculateMedian(gsrCalSamples, gsrCalCount);
        isCalibrated = true;
        gsrState = GSR_RUNNING;
        Serial.printf("[GSR] Calibration done, baseline=%d, validSamples=%d\n", gsrBaseline, gsrCalCount);
      } else {
        gsrBaseline = 0;
        isCalibrated = false;
        gsrState = GSR_IDLE;
        Serial.printf("[GSR] Calibration failed, validSamples=%d (need >= %d)\n",
                      gsrCalCount, GSR_MIN_CAL_SAMPLES);
      }
      gsrDelta = 0;
      keyLed.setLed(false);
    }
    return;
  }

  if (isCalibrated && gsrBaseline > 0) {
    gsrDelta = gsrValue - gsrBaseline;
    gsrState = GSR_RUNNING;
  } else {
    gsrDelta = 0;
    gsrState = GSR_IDLE;
  }
}

int readGSRAverage() {
  return currentGsr;
}

int calculateMedian(int *arr, int len) {
  for (int i = 1; i < len; i++) {
    int key = arr[i];
    int j = i - 1;
    while (j >= 0 && arr[j] > key) {
      arr[j + 1] = arr[j];
      j--;
    }
    arr[j + 1] = key;
  }

  if ((len & 1) == 1) {
    return arr[len / 2];
  }
  int mid = len / 2;
  return (arr[mid - 1] + arr[mid]) / 2;
}

const char *getGsrStatus() {
  if (gsrState == GSR_CALIBRATING) {
    return "Calibrating";
  }
  if (isCalibrated) {
    return "Calibrated";
  }
  return "NotCalibrated";
}

bool postHealthJson(int heartRate, int hrv) {
  char url[96];
  snprintf(url, sizeof(url), "http://%s:%d%s", SERVER_HOST, SERVER_PORT, HEALTH_PATH);

  char ts[32];
  formatIso8601Local(ts, sizeof(ts));

  StaticJsonDocument<512> doc;
  doc["device_id"] = DEVICE_ID;
  doc["timestamp"] = ts;
  doc["heart_rate"] = heartRate;
  doc["hrv"] = hrv;
  doc["gsr_delta"] = gsrDelta;
  doc["gsr_baseline"] = gsrBaseline;
  doc["is_calibrated"] = isCalibrated;
  doc["gsr_adc"] = currentGsr;

  char payload[512];
  size_t n = serializeJson(doc, payload, sizeof(payload));
  if (n == 0 || n >= sizeof(payload)) {
    Serial.println(F("[HTTP] JSON serialize failed or buffer too small"));
    return false;
  }

  HTTPClient http;
  http.setTimeout(HTTP_TIMEOUT_MS);
  http.setConnectTimeout(HTTP_TIMEOUT_MS);

  if (!http.begin(url)) {
    Serial.println(F("[HTTP] begin failed (invalid URL?)"));
    return false;
  }

  http.addHeader("Content-Type", "application/json");

  int code = http.POST(String(payload));
  if (code > 0) {
    Serial.printf("[HTTP] POST code: %d\n", code);
    if (code < 200 || code >= 300) {
      Serial.println(http.getString());
    }
  } else {
    Serial.printf("[HTTP] POST failed: %s\n", http.errorToString(code).c_str());
  }

  http.end();
  return code >= 200 && code < 300;
}
