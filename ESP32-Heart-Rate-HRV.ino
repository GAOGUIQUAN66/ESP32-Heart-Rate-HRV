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
#include <esp_adc_cal.h>
#include <driver/adc.h>

#if !defined(ADC_ATTEN_DB_11) && defined(ADC_ATTEN_11db)
#define ADC_ATTEN_DB_11 ADC_ATTEN_11db
#endif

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

#define UPLOAD_INTERVAL_MS    1000
#define HR_MIN_BPM            40
#define HR_MAX_BPM            200
#define HRV_MIN_MS            5
#define HRV_MAX_MS            400
#define GSR_REPORT_SCALE      10.0f
#define GSR_COND_MIN_US       1.0f
#define GSR_COND_MAX_US       100.0f
#define GSR_SCR_ABS_MAX_US    100.0f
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
#define HRV_RECENT_RR_COUNT   4
#define BPM_AVG_WINDOW        8
#define RR_JUMP_MAX_MS        220
#define GSR_ANALOG_PIN        34
#define GSR_SAMPLE_COUNT      10
#define GSR_BUTTON_PIN        4
#define GSR_LED_PIN           2
#define BUTTON_DEBOUNCE_MS    50
#define GSR_SAMPLE_INTERVAL_MS 50
#define GSR_CALC_INTERVAL_MS  1000
#define GSR_SCL_EMA_TAU_SEC   30.0f
#define GSR_CAL_SCL_MS        20000
#define GSR_CAL_MIN_VALID_POINTS 8
#define GSR_READY_MIN_US      0.30f
#define GSR_READY_STREAK_NEED 3
#define R_PULLDOWN            100000.0f
#define GSR_SUPPLY_VOLTAGE    5.0f
#define GSR_VCC_SENSE         GSR_SUPPLY_VOLTAGE
#define GSR_VCC_ADC           3.3f
#define OPAMP_GAIN            2.0f
// Effective analog path scale from front-end output to ADC pin.
// Keep 1.0f if no extra divider/attenuator exists before GPIO34.
#define GSR_FRONTEND_SCALE    1.0f
#define GSR_EFFECTIVE_GAIN    (OPAMP_GAIN * GSR_FRONTEND_SCALE)
#define GSR_ADC_V_MIN         0.01f
#define GSR_VOUT_MAX_FRAC     0.98f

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
unsigned long lastGsrSampleMs = 0;
unsigned long lastGsrCalcMs = 0;
float gsrConductance = 0.0f;
float gsrScl = 0.0f;
float gsrScr = 0.0f;
bool gsrSclReady = false;
esp_adc_cal_characteristics_t gsrAdcChars;
uint8_t gsrReadyStreak = 0;
uint16_t gsrCalValidPoints = 0;
unsigned long gsrCalStageStartMs = 0;

enum GSRCalState {
  GSR_WAIT_START = 0,
  GSR_WAIT_SIGNAL,
  GSR_BUILD_SCL,
  GSR_RUNNING
};
GSRCalState gsrCalState = GSR_WAIT_START;

// ============ 功能函数声明 ============
bool connectWiFiBlocking();
void ensureWiFi();
void checkWifiJustConnected();
bool syncNtpTime();
void formatIso8601Local(char *buf, size_t len);
int computeHrvRmssdMs();
void pushRrInterval(long deltaMs);
void postHealthJson(int heartRate, int hrv, float scl, float scr);
void processHeartSensor(long irValue);
void handleGSRSignal();
void checkCalibrationButton();
static bool isFiniteF(float x);
static bool isHealthDataValid(long irValue, int hr, int hrv, float scl, float scr);

// ============ setup ============
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(200);
  Serial.println();
  Serial.println(F("--- ESP32 HR/HRV upload ---"));
  Serial.printf("GSR sensor init on GPIO %d\n", GSR_ANALOG_PIN);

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
  keyLed.setLed(false);
  analogSetPinAttenuation(GSR_ANALOG_PIN, ADC_11db);
  esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_11, ADC_WIDTH_BIT_12, 1100, &gsrAdcChars);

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
  Serial.println(F("[GSR] Press button to start calibration."));
  Serial.println(F("Loop: upload every 3 s when HR/HRV/GSR all valid"));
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
  handleGSRSignal();
  processHeartSensor(irValue);

  // Recalculate HRV every second using accumulated RR intervals
  unsigned long now = millis();
  if (now - lastHrvCalc >= 1000) {
    lastHrvCalc = now;
    if (rrCount >= 3) {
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
    lastUploadMs = now;
    float sclReport = gsrScl * GSR_REPORT_SCALE;
    float scrReport = gsrScr * GSR_REPORT_SCALE;
    if (isHealthDataValid(irValue, beatAvg, currentHrv, sclReport, scrReport)) {
      Serial.printf("上传 -> 心率:%d HRV:%d SCL:%.2f SCR:%.2f\n",
                    beatAvg, currentHrv, sclReport, scrReport);
      postHealthJson(beatAvg, currentHrv, sclReport, scrReport);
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
  uint8_t recentCount = (rrCount < HRV_RECENT_RR_COUNT) ? rrCount : HRV_RECENT_RR_COUNT;
  if (recentCount < 3) {
    return 0;
  }
  uint8_t start = rrCount - recentCount;
  double sumSq = 0.0;
  for (uint8_t i = start + 1; i < rrCount; i++) {
    long d = (long)rrBuf[i] - (long)rrBuf[i - 1];
    sumSq += (double)d * (double)d;
  }
  uint8_t diffCount = recentCount - 1;
  double meanSq = sumSq / (double)diffCount;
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
    unsigned long beatTsMs = millis();
    long delta = beatTsMs - lastBeat;
    lastBeat = beatTsMs;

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
    Serial.print(F(" | GSR: "));
    Serial.print(gsrConductance * GSR_REPORT_SCALE, 2);
    Serial.print(F(" | SCL: "));
    Serial.print(gsrScl * GSR_REPORT_SCALE, 2);
    Serial.print(F(" | SCR: "));
    Serial.println(gsrScr * GSR_REPORT_SCALE, 2);
  }
}

static bool isFiniteF(float x) {
  return !isnan(x) && !isinf(x);
}

static bool isHealthDataValid(long irValue, int hr, int hrv, float scl, float scr) {
  if (irValue <= IR_FINGER_THRESHOLD) {
    return false;
  }
  if (hr <= 0 || hr < HR_MIN_BPM || hr > HR_MAX_BPM) {
    return false;
  }
  if (hrv <= 0 || hrv < HRV_MIN_MS || hrv > HRV_MAX_MS) {
    return false;
  }
  if (!isFiniteF(scl) || !isFiniteF(scr)) {
    return false;
  }
  if (scl < GSR_COND_MIN_US || scl > GSR_COND_MAX_US) {
    return false;
  }
  if (fabsf(scr) > GSR_SCR_ABS_MAX_US) {
    return false;
  }
  if (gsrCalState != GSR_RUNNING) {
    return false;
  }
  if (!gsrSclReady) {
    return false;
  }
  return true;
}

void checkCalibrationButton() {
  if (!keyLed.wasPressed()) {
    return;
  }
  gsrCalState = GSR_WAIT_SIGNAL;
  gsrScl = 0.0f;
  gsrScr = 0.0f;
  gsrSclReady = false;
  gsrReadyStreak = 0;
  gsrCalValidPoints = 0;
  gsrCalStageStartMs = millis();
  keyLed.setLed(true);
  Serial.println(F("[GSR] Calibration started. Please relax and keep stable contact."));
}

void handleGSRSignal() {
  unsigned long now = millis();
  if (now - lastGsrSampleMs < GSR_SAMPLE_INTERVAL_MS) {
    return;
  }
  lastGsrSampleMs = now;

  uint32_t adcRaw = (uint32_t)currentGsr;
  uint32_t voltageMv = esp_adc_cal_raw_to_voltage(adcRaw, &gsrAdcChars);
  float vOut = (float)voltageMv / 1000.0f;
  float vOutLimit = fminf(GSR_EFFECTIVE_GAIN * GSR_VCC_SENSE, GSR_VCC_ADC);
  float vOutMax = vOutLimit * GSR_VOUT_MAX_FRAC;
  float rSkin = 0.0f;
  if (vOut < GSR_ADC_V_MIN || vOut >= vOutMax) {
    gsrConductance = 0.0f;
  } else {
    float denom = (GSR_EFFECTIVE_GAIN * GSR_VCC_SENSE - vOut);
    if (denom <= 0.001f) {
      gsrConductance = 0.0f;
    } else {
      rSkin = R_PULLDOWN * denom / vOut;
      gsrConductance = 1000000.0f / rSkin;
      if (gsrConductance > GSR_COND_MAX_US) {
        gsrConductance = GSR_COND_MAX_US;
      }
    }
  }

  if (now - lastGsrCalcMs >= GSR_CALC_INTERVAL_MS) {
    lastGsrCalcMs = now;
    float dtSec = (float)GSR_CALC_INTERVAL_MS / 1000.0f;
    float alpha = 1.0f - expf(-dtSec / GSR_SCL_EMA_TAU_SEC);

    if (gsrCalState == GSR_WAIT_SIGNAL) {
      if (gsrConductance >= GSR_READY_MIN_US) {
        if (gsrReadyStreak < 255) {
          gsrReadyStreak++;
        }
      } else {
        gsrReadyStreak = 0;
      }
      if (gsrReadyStreak >= GSR_READY_STREAK_NEED) {
        gsrCalState = GSR_BUILD_SCL;
        gsrCalStageStartMs = now;
        gsrScl = gsrConductance;
        gsrSclReady = true;
        gsrCalValidPoints = 1;
        Serial.println(F("[GSR] Signal ready. Building SCL baseline..."));
      }
      gsrScr = 0.0f;
    } else if (gsrCalState == GSR_BUILD_SCL) {
      // Filter out zero/invalid samples during calibration.
      if (gsrConductance > 0.0f) {
        if (!gsrSclReady) {
          gsrScl = gsrConductance;
          gsrSclReady = true;
        } else {
          gsrScl += alpha * (gsrConductance - gsrScl);
        }
        if (gsrCalValidPoints < 65535) {
          gsrCalValidPoints++;
        }
      }
      gsrScr = 0.0f;
      if ((now - gsrCalStageStartMs >= GSR_CAL_SCL_MS) &&
          (gsrCalValidPoints >= GSR_CAL_MIN_VALID_POINTS)) {
        gsrCalState = GSR_RUNNING;
        keyLed.setLed(false);
        Serial.printf("[GSR] Calibration done. SCL baseline locked: %.2f uS (valid=%u)\n",
                      gsrScl, gsrCalValidPoints);
      }
    } else if (gsrCalState == GSR_RUNNING) {
      // After calibration, keep baseline fixed and only track SCR differences.
      gsrScr = gsrConductance - gsrScl;
    } else {
      gsrScr = 0.0f;
    }

    const char *stateText = "WAIT_START";
    if (gsrCalState == GSR_WAIT_SIGNAL) {
      stateText = "WAIT_SIGNAL";
    } else if (gsrCalState == GSR_BUILD_SCL) {
      stateText = "BUILD_SCL";
    } else if (gsrCalState == GSR_RUNNING) {
      stateText = "RUNNING";
    }
    if (gsrConductance > 0.0f) {
      Serial.printf("GSR[%s] | ADC12:%lu | Vout:%.3fV | Rskin:%.1fk | GSR:%.2fuS | SCL:%.2f | SCR:%.2f\n",
                    stateText, (unsigned long)adcRaw, vOut, rSkin / 1000.0f,
                    gsrConductance * GSR_REPORT_SCALE,
                    gsrScl * GSR_REPORT_SCALE,
                    gsrScr * GSR_REPORT_SCALE);
    }
  }
}

void postHealthJson(int heartRate, int hrv, float scl, float scr) {
  char url[96];
  snprintf(url, sizeof(url), "http://%s:%d%s", SERVER_HOST, SERVER_PORT, HEALTH_PATH);

  char ts[32];
  formatIso8601Local(ts, sizeof(ts));

  StaticJsonDocument<512> doc;
  doc["device_id"] = DEVICE_ID;
  doc["timestamp"] = ts;
  doc["heart_rate"] = heartRate;
  doc["hrv"] = hrv;
  doc["scl"] = scl;
  doc["scr"] = scr;

  char payload[512];
  size_t n = serializeJson(doc, payload, sizeof(payload));
  if (n == 0 || n >= sizeof(payload)) {
    Serial.println(F("[HTTP] JSON serialize failed or buffer too small"));
    return;
  }

  HTTPClient http;
  http.setTimeout(HTTP_TIMEOUT_MS);
  http.setConnectTimeout(HTTP_TIMEOUT_MS);

  if (!http.begin(url)) {
    Serial.println(F("[HTTP] begin failed (invalid URL?)"));
    return;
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
}
