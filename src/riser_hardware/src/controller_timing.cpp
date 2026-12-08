#include "controller_timing.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <controller_interface/controller_interface_base.hpp>
#include <dlfcn.h>

namespace {
using controller_interface::ControllerInterfaceBase;
using controller_interface::ControllerUpdateStatus;
using TriggerUpdate = ControllerUpdateStatus (*)(ControllerInterfaceBase *,
                                                 const rclcpp::Time &,
                                                 const rclcpp::Duration &);

// The real hardware launch preloads this library so Jazzy's manager calls this
// wrapper even for stock controller plugins. The original function owns all
// scheduling, execution, and error handling.
constexpr char kTriggerSymbol[] =
    "_ZN20controller_interface23ControllerInterfaceBase14trigger_update"
    "ERKN6rclcpp4TimeERKNS1_8DurationE";
const auto trigger_update_original =
    reinterpret_cast<TriggerUpdate>(dlsym(RTLD_NEXT, kTriggerSymbol));

thread_local riser_hardware::ControllerTiming *current_cycle = nullptr;
} // namespace

namespace riser_hardware {
bool ControllerTiming::available() {
  Dl_info wrapper{}, resolved{};
  return trigger_update_original &&
         dladdr(reinterpret_cast<void *>(&available), &wrapper) &&
         dladdr(dlsym(RTLD_DEFAULT, kTriggerSymbol), &resolved) &&
         wrapper.dli_fbase == resolved.dli_fbase;
}

void ControllerTiming::begin_cycle() {
  for (auto &entry : entries)
    entry.update_ns = 0;
  unlisted_updates = 0;
  current_cycle = this;
}

void ControllerTiming::end_cycle() {
  if (current_cycle == this)
    current_cycle = nullptr;
}
} // namespace riser_hardware

ControllerUpdateStatus ControllerInterfaceBase::trigger_update(
    const rclcpp::Time &time, const rclcpp::Duration &period) {
  if (!current_cycle)
    return trigger_update_original(this, time, period);

  const char *name = get_node()->get_name();
  auto &entries = current_cycle->entries;
  const auto entry = std::find_if(entries.begin(), entries.end(),
                                  [name](const auto &e) { return e.name == name; });
  if (entry == entries.end()) {
    ++current_cycle->unlisted_updates;
    return trigger_update_original(this, time, period);
  }

  // For async controllers, Jazzy reports the last worker duration, which
  // cannot be assigned to this communication cycle.
  entry->update_ns = NAN;
  const auto result = trigger_update_original(this, time, period);
  if (!is_async() && result.execution_time)
    entry->update_ns = result.execution_time->count();
  return result;
}
