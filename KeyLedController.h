#pragma once

#include <Arduino.h>

class KeyLedController {
 public:
  KeyLedController(uint8_t buttonPin, uint8_t ledPin, unsigned long debounceMs);

  void begin();
  void update();
  bool wasPressed();
  void setLed(bool on);

 private:
  uint8_t _buttonPin;
  uint8_t _ledPin;
  unsigned long _debounceMs;
  unsigned long _lastDebounceMs;
  int _lastReading;
  int _stableState;
  bool _pressedEvent;
};
