#pragma once

#include <array>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <vector>
#include "pin_config.h"

// Only the Wire operations used by board_touch.h are modeled here.
struct FakeWire {
  uint8_t active = 0;
  bool cst = false;
  bool ft = false;
  bool initOk = true;
  std::vector<uint8_t> probes;
  std::array<uint8_t, 5> report = {1, 0x01, 0x99, 0x01, 0xF5};
  size_t received = 5;
  size_t reads = 0;

  bool begin(int sda, int scl) {
    assert(sda == IIC_SDA && scl == IIC_SCL);
    return true;
  }
  void beginTransmission(uint8_t address) { active = address; }
  void write(uint8_t reg) { assert(reg == 0x02); }
  int endTransmission(bool stop = true) {
    if (stop) probes.push_back(active);
    return (active == 0x15 && cst) || (active == 0x38 && ft) ? 0 : 2;
  }
  size_t requestFrom(uint8_t address, size_t length) {
    assert(active == address && length == report.size());
    ++reads;
    return received;
  }
  size_t readBytes(uint8_t *dst, size_t length) {
    assert(length == report.size());
    std::memcpy(dst, report.data(), length);
    return length;
  }
};

inline FakeWire Wire;
