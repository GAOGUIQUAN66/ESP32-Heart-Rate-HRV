#include "GSRSensor.h"

GSRSensor::GSRSensor(uint8_t analogPin, uint8_t sampleCount)
    : _analogPin(analogPin),
      _sampleCount(sampleCount),
      _samples(nullptr),
      _index(0),
      _sum(0),
      _ready(false) {}

void GSRSensor::begin() {
  if (_sampleCount == 0) {
    _sampleCount = 1;
  }

  _samples = new int[_sampleCount];
  for (uint8_t i = 0; i < _sampleCount; i++) {
    _samples[i] = 0;
  }

  pinMode(_analogPin, INPUT);
  _ready = true;
}

void GSRSensor::update() {
  if (!_ready || _samples == nullptr) {
    return;
  }

  _sum -= _samples[_index];
  _samples[_index] = analogRead(_analogPin);
  _sum += _samples[_index];
  _index = (_index + 1) % _sampleCount;
}

int GSRSensor::getAverage() const {
  if (!_ready || _samples == nullptr || _sampleCount == 0) {
    return 0;
  }
  return (int)(_sum / _sampleCount);
}
