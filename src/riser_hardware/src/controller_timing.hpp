#pragma once

#include <string>
#include <vector>

namespace riser_hardware {
struct ControllerTiming {
  struct Entry {
    std::string name;
    double update_ns = 0;
  };
  std::vector<Entry> entries;
  double unlisted_updates = 0;

  static bool available();
  void begin_cycle();
  void end_cycle();
};
} // namespace riser_hardware
