#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace riser_hardware {
struct TimestampWords {
  double lo = NAN, hi = NAN;
  void set(uint64_t ns, bool wide = true) {
    lo = static_cast<uint32_t>(ns);
    hi = wide ? static_cast<double>(static_cast<uint32_t>(ns >> 32)) : NAN;
  }
};

enum class CapturePhase { Read, Command, Send };

struct StateBinding {
  std::string group, field;
  const double *value;
  CapturePhase phase;

  StateBinding(const std::string &group, const std::string &field,
               const double *value, CapturePhase phase = CapturePhase::Read)
      : group(group), field(field), value(value), phase(phase) {}
};

// One producer (the hardware loop) and one consumer (the bag writer).
class CycleProfile {
public:
  using Clock = std::chrono::steady_clock;

  std::string start(const std::string &directory,
                    std::vector<StateBinding> bindings, uint32_t cycle_ns,
                    bool inhibited);
  std::string stop();
  ~CycleProfile() { stop(); }

  bool running() const { return enabled_.load(); }
  void read(Clock::time_point entry, Clock::duration interval,
            int64_t acquisition_ns, Clock::time_point acquisition);
  void commands();
  void write(Clock::time_point entry, int io_errors);

private:
  static constexpr size_t kCapacity = 8192;
  static constexpr size_t kMaxStates = 256;
  struct Sample {
    int64_t acquisition_ns = 0;
    int64_t entry_ns = 0, interval_ns = 0, read_ns = 0, update_ns = 0;
    int64_t write_ns = 0, cycle_ns = 0, command_offset_ns = 0;
    uint64_t sequence = 0, dropped = 0;
    int write_errors = 0;
    std::array<double, kMaxStates> states{};
  };
  using Ring = std::array<Sample, kCapacity>;

  std::unique_ptr<Ring> ring_;
  std::vector<StateBinding> bindings_;
  Sample sample_;
  Clock::time_point read_entry_, read_end_, acquisition_;
  std::array<std::vector<size_t>, 3> phase_fields_;
  std::string uri_;
  // Service/lifecycle callers serialize start and stop. The update thread
  // takes this gate only with a single nonblocking attempt.
  std::atomic<bool> enabled_{false};
  std::atomic_flag gate_ = ATOMIC_FLAG_INIT;
  bool enter();
  void copy_fields(CapturePhase phase);
  alignas(64) std::atomic<uint64_t> head_{0};
  alignas(64) std::atomic<uint64_t> tail_{0};
  std::atomic<bool> stopping_{false}, failed_{false};
  uint64_t dropped_ = 0;
  std::thread writer_;
};
} // namespace riser_hardware
