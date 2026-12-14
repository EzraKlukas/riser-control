#pragma once

#include "cycle_profile.hpp"

#include <array>
#include <cerrno>
#include <cstdint>
#include <dlfcn.h>
#include <ecrt.h>
#include <riser_hardware/g5_topology.hpp>

namespace riser_hardware {
class DcProfile {
  // ABI of the optional IgH 1.6.13 patch. Keep stock IgH usable for captures
  // of PDOs and host timings.
  struct Read {
    uint64_t value;
    uint16_t position, address, working_counter;
    uint8_t width, frame;
  };
  struct Request {
    uint32_t configure, count;
    std::array<Read, 12> reads;
  };
  static_assert(sizeof(Read) == 16 && sizeof(Request) == 200);
  using Exchange = int (*)(ec_master_t *, Request *);

  struct Sample {
    TimestampWords time;
    double width = 0, wkc = NAN, frame = NAN;
  };
  std::array<Sample, 12> samples_{};
  Request request_{};
  Exchange exchange_ = nullptr;
  int setup_result_ = -ENOSYS;
  double io_result_ = -ENOSYS;

public:
  int configure(ec_master_t *master, const std::vector<G5Identity> &slaves) {
    *this = {};
    // Drives lead the chain and need both clock registers. Use the remaining
    // capture slots for downstream terminals in ring order.
    for (size_t i = 0; i < slaves.size(); ++i) {
      const bool g5 = slaves[i].vendor == kOmronVendor &&
                      supported_g5_product(slaves[i].product);
      if (request_.count + (g5 ? 2 : 1) > request_.reads.size())
        break;
      auto &clock = request_.reads[request_.count++];
      clock.position = i;
      clock.address = 0x0910;
      if (g5) {
        auto &sync0 = request_.reads[request_.count++];
        sync0.position = i;
        sync0.address = 0x0990;
      }
    }
    exchange_ = reinterpret_cast<Exchange>(
        dlsym(RTLD_DEFAULT, "ecrt_master_riser_dc_profile"));
    request_.configure = 1;
    if (exchange_)
      setup_result_ = exchange_(master, &request_);
    request_.configure = 0;
    return setup_result_;
  }

  void capture(ec_master_t *master, bool receive_ok) {
    io_result_ = setup_result_ ? setup_result_ : exchange_(master, &request_);
    for (size_t i = 0; i < request_.count; ++i) {
      auto &sample = samples_[i];
      const auto &read = request_.reads[i];
      sample = {};
      if (io_result_ != 0)
        continue;
      sample.width = read.width;
      if (!receive_ok || !read.frame)
        continue;
      sample.frame = read.frame;
      sample.wkc = read.working_counter;
      if (read.working_counter == 1)
        sample.time.set(read.value, read.width == 8);
    }
  }

  void bind(std::vector<StateBinding> &bindings) const {
    bindings.emplace_back("ethercat", "dc_profile_result", &io_result_);
    for (size_t i = 0; i < request_.count; ++i) {
      const auto &read = request_.reads[i];
      const auto &sample = samples_[i];
      const auto group = "ethercat_slave_" + std::to_string(read.position);
      const std::string field = read.address == 0x0910 ? "dc_0910" : "sync0_0990";
      bindings.emplace_back(group, field + "_ns_lo", &sample.time.lo);
      bindings.emplace_back(group, field + "_ns_hi", &sample.time.hi);
      bindings.emplace_back(group, field + "_width_bytes", &sample.width);
      bindings.emplace_back(group, field + "_wkc", &sample.wkc);
      bindings.emplace_back(group, field + "_frame", &sample.frame);
    }
  }
};
} // namespace riser_hardware
