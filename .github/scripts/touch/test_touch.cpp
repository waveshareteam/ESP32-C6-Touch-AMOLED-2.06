#include <algorithm>
#include <string>
#include "board_touch.h"

int main() {
  BoardTouch touch;
  int16_t x = 0, y = 0;
  assert(!touch.readPoint(x, y));

  // Five attempts and four pauses. Missing touch must not block the application.
  assert(touch.begin() == nullptr);
  assert(Wire.probes.size() == 10);
  assert(std::count(delays.begin(), delays.end(), 500) == 4);
  assert(!touch.readPoint(x, y));

  Wire = {};
  delays.clear();
  resetLevels.clear();
  Wire.ft = true;
  assert(std::string(touch.begin()) == "FT6146 (0x38)");
  assert(Wire.probes == std::vector<uint8_t>({0x15, 0x38}));
  assert(resetLevels == std::vector<int>({LOW, HIGH}));
  assert(delays == std::vector<int>({20, 120}));
  assert(interrupt && !touch.readPoint(x, y) && Wire.reads == 0);
  interrupt(context);
  assert(touch.readPoint(x, y) && x == 409 && y == 501);
  assert(!touch.readPoint(x, y) && Wire.reads == 1);

  // A new probe detaches the FT handler. CST takes priority and is polled.
  Wire.cst = true;
  Wire.probes.clear();
  assert(std::string(touch.begin()) == "CST820B (0x15)");
  assert(!interrupt && Wire.probes == std::vector<uint8_t>({0x15}));
  Wire.report = {1, 0x80, 42, 0, 15};
  assert(touch.readPoint(x, y) && x == 42 && y == 15);
  Wire.report[1] = 0x40;  // Release
  assert(!touch.readPoint(x, y));
  Wire.report = {0, 0, 0, 0, 0};
  assert(!touch.readPoint(x, y));
  Wire.report = {1, 1, 0x9A, 0, 1};  // X == 410 is outside the panel.
  assert(!touch.readPoint(x, y));
  Wire.report = {1, 0, 0, 0, 0};
  Wire.received = 4;
  assert(!touch.readPoint(x, y));
  Wire.initOk = false;
  assert(touch.begin() == nullptr && !touch.readPoint(x, y));
}
