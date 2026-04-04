#pragma once

#include <Arduino.h>

class GSRSensor {
 public:
  GSRSensor(uint8_t analogPin, uint8_t sampleCount);

  void begin();
  void update();
  int getAverage() const;

 private:
  uint8_t _analogPin;
  uint8_t _sampleCount;
  int *_samples;
  uint8_t _index;
  long _sum;
  bool _ready;
};
