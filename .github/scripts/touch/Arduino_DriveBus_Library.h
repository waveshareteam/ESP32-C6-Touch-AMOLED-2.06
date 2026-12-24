#pragma once

#include <memory>
#include "Wire.h"

enum { LOW, HIGH, OUTPUT, INPUT_PULLUP, FALLING };
inline std::vector<int> resetLevels;
inline std::vector<int> delays;
inline void (*interrupt)(void *) = nullptr;
inline void *context = nullptr;

inline void pinMode(int pin, int mode) {
  assert((pin == TP_INT && mode == INPUT_PULLUP) || (pin == TP_RESET && mode == OUTPUT));
}
inline void digitalWrite(int pin, int level) {
  assert(pin == TP_RESET);
  resetLevels.push_back(level);
}
inline void delay(int ms) { delays.push_back(ms); }
inline void attachInterruptArg(int pin, void (*fn)(void *), void *arg, int mode) {
  assert(pin == TP_INT && mode == FALLING);
  interrupt = fn;
  context = arg;
}
inline void detachInterrupt(int pin) {
  assert(pin == TP_INT);
  interrupt = nullptr;
  context = nullptr;
}

struct Arduino_HWIIC {
  Arduino_HWIIC(int, int, FakeWire *) {}
};

template <int Address>
struct FakeDriver {
  FakeDriver(std::shared_ptr<Arduino_HWIIC>, uint8_t address) { assert(address == Address); }
  bool begin() { return Wire.initOk; }
};

using Arduino_CST816x = FakeDriver<0x15>;
using Arduino_FT3x68 = FakeDriver<0x38>;
