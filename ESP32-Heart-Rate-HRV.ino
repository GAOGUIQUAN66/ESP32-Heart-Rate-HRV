/*
  MAX30105 Breakout: Output all the raw Red/IR/Green readings
  By: Nathan Seidle @ SparkFun Electronics
  Date: October 2nd, 2016
  https://github.com/sparkfun/MAX30105_Breakout

  Outputs all Red/IR/Green values.

  Hardware Connections (Breakoutboard to Arduino):
  -5V = 5V (3.3V is allowed)
  -GND = GND
  -SDA = A4 (or SDA)
  -SCL = A5 (or SCL)
  -INT = Not connected

  The MAX30105 Breakout can handle 5V or 3.3V I2C logic. We recommend powering the board with 5V
  but it will also run at 3.3V.

  This code is released under the [MIT License](http://opensource.org/licenses/MIT).
*/

#include <Wire.h>
#include "MAX30105.h"
#include "heartRate.h"    // 1. 修正：加入心跳偵測演算法
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

MAX30105 particleSensor;
BLECharacteristic *pCharacteristic;

// --- 修正後的變數宣告 ---
long lastBeat = 0;    
float beatsPerMinute; 
int beatAvg;          
byte rates[4];        // 儲存最近 4 次心率
byte rateSpot = 0;    

void setup() {
  Serial.begin(115200);
  
  if (!particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("找不到 MAX30102！");
    while (1);
  }
  
  particleSensor.setup(); 
  particleSensor.setPulseAmplitudeRed(0x0A); // 降低紅光強度，省電且減少雜訊
  particleSensor.setPulseAmplitudeGreen(0);  // 關閉綠光

  // 藍牙初始化
  BLEDevice::init("TZUCHI_BPM_MONITOR");
  BLEServer *pServer = BLEDevice::createServer();
  BLEService *pService = pServer->createService("4fafc201-1fb5-459e-8fcc-c5c9c331914b");
  pCharacteristic = pService->createCharacteristic(
                      "beb5483e-36e1-4688-b7f5-ea07361b26a8",
                      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY
                    );
  pCharacteristic->addDescriptor(new BLE2902());
  pService->start();
  pServer->getAdvertising()->start();
  Serial.println("--- 系統啟動，等待心跳訊號 ---");
}

void loop() {
  long irValue = particleSensor.getIR();

  // 2. 使用 heartRate.h 裡面的函式偵測心跳
  if (checkForBeat(irValue) == true) {
    long delta = millis() - lastBeat;
    lastBeat = millis();

    beatsPerMinute = 60 / (delta / 1000.0);

    if (beatsPerMinute < 255 && beatsPerMinute > 20) {
      rates[rateSpot++] = (byte)beatsPerMinute;
      rateSpot %= 4;

      beatAvg = 0;
      for (byte x = 0 ; x < 4 ; x++) beatAvg += rates[x];
      beatAvg /= 4;
    }
  }

  if (irValue > 50000) {
    Serial.print("BPM: "); Serial.print(beatsPerMinute);
    Serial.print(" | Avg BPM: "); Serial.println(beatAvg);

    // 發送平均後的穩定 BPM 到手機
    String bpmMsg = "BPM: " + String(beatAvg);
    pCharacteristic->setValue(bpmMsg.c_str());
    pCharacteristic->notify();
  }
  delay(10);
}