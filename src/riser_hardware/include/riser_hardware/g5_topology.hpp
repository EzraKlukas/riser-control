#pragma once
#include <algorithm>
#include <cstdint>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace riser_hardware {
inline constexpr uint32_t kOmronVendor = 0x00000083;
inline constexpr uint32_t kKn04lProduct = 0x00000004;
inline constexpr uint32_t kKn15hProduct = 0x0000000a;
inline constexpr uint32_t kG5Revision = 0x00020001;

inline bool supported_g5_product(uint32_t product) {
  return product == kKn04lProduct || product == kKn15hProduct;
}

struct G5Identity {
  uint32_t vendor, product, revision, alias, serial;
};
struct AxisAddress {
  std::string name;
  uint32_t ring, alias, serial;
  bool enabled;
  uint32_t product = kKn04lProduct;
};

// Non-real-time commissioning check. Excluded drives may be absent. Every
// drive actually on the ring must match one commissioned physical location.
inline void validate_topology(const std::vector<AxisAddress> &axes,
                              const std::vector<G5Identity> &ring,
                              const std::set<uint32_t> &peripherals = {}) {
  std::set<uint32_t> assigned, serials;
  for (const auto &a : axes) {
    if (!supported_g5_product(a.product) || a.ring > UINT16_MAX ||
        a.alias > UINT16_MAX)
      throw std::runtime_error("Invalid product, ring position or alias: " + a.name);
    if (!assigned.insert(a.ring).second ||
        (a.serial && !serials.insert(a.serial).second))
      throw std::runtime_error("Duplicate ring position or serial: " + a.name);
    if (a.ring >= ring.size() || peripherals.count(a.ring)) {
      if (a.enabled)
        throw std::runtime_error("Missing enabled drive: " + a.name);
      continue;
    }
    const auto &drive = ring[a.ring];
    if (drive.vendor != kOmronVendor || drive.product != a.product ||
        drive.revision != kG5Revision || drive.alias != a.alias ||
        (a.serial && drive.serial != a.serial) ||
        (!a.serial &&
         (ring.size() - peripherals.size() != 1 || a.name != "bottom_motor")))
      throw std::runtime_error(
          "G5 identity mismatch or uncommissioned serial: " + a.name);
  }
  for (size_t position = 0; position < ring.size(); ++position)
    if (!assigned.count(position) && !peripherals.count(position))
      throw std::runtime_error("Unassigned EtherCAT slave at " +
                               std::to_string(position));
}
} // namespace riser_hardware
