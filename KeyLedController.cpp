#include "KeyLedController.h"

KeyLedController::KeyLedController(uint8_t buttonPin, uint8_t ledPin, unsigned long debounceMs)
    : _buttonPin(buttonPin),
      _ledPin(ledPin),
      _debounceMs(debounceMs),
      _lastDebounceMs(0),
      _lastReading(HIGH),
      _stableState(HIGH),
      _pressedEvent(false) {}

void KeyLedController::begin() {
  pinMode(_buttonPin, INPUT_PULLUP);
  pinMode(_ledPin, OUTPUT);
  digitalWrite(_ledPin, LOW);
}

void KeyLedController::update() {
  int reading = digitalRead(_buttonPin);
  unsigned long now = millis();

  if (reading != _lastReading) {
    _lastDebounceMs = now;
    _lastReading = reading;
  }

  if (now - _lastDebounceMs < _debounceMs) {
    return;
  }

  if (reading != _stableState) {
    _stableState = reading;
    if (_stableState == LOW) {
      _pressedEvent = true;
    }
  }
}

bool KeyLedController::wasPressed() {
  if (!_pressedEvent) {
    return false;
  }
  _pressedEvent = false;
  return true;
}

void KeyLedController::setLed(bool on) {
  digitalWrite(_ledPin, on ? HIGH : LOW);
}
