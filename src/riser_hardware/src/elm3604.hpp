#pragma once

#include "cycle_profile.hpp"
#include "pdo_access.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <ecrt.h>
#include <hardware_interface/handle.hpp>
#include <sstream>
#include <string>
#include <vector>

namespace riser_hardware {
struct Elm3604 {
  static constexpr uint32_t vendor = 2, coupler = 0x044c2c52;
  static constexpr uint32_t product = 0x50219349, revision = 0x00130002;
  static constexpr uint32_t cycle_ns = 1'000'000;
  static constexpr std::array<const char *, 6> fields{
      "force.x", "force.y", "force.z", "torque.x", "torque.y", "torque.z"};
  static constexpr std::array<unsigned, 3> channel_field{3, 2, 1};

  ec_domain_t *domain = nullptr;
  ec_slave_config_t *slave = nullptr;
  const uint8_t *data = nullptr;
  std::array<unsigned, 4> status{}, sample{};
  std::array<int, 4> previous_counter{-1, -1, -1, -1};
  std::array<double, 3> uv_per_v_per_count{};
  std::array<std::array<double, 6>, 6> matrix{};
  std::array<double, 6> left{};
  int timestamp_lo = -1, timestamp_hi = -1;
  TimestampWords timestamp;
  double valid = 0, left_mask = 0b001110;
  double wkc = NAN, wc_state = NAN, operational = 0;
  std::array<double, 4> headers{}, counter_delta{}, raw_counts{};

  bool configure(ec_master_t *master, unsigned position,
                 const std::string &coefficients, const std::string &amplifier,
                 uint32_t sync0_shift_ns, bool capture) {
    std::istringstream input(coefficients);
    for (auto &row : matrix)
      for (double &value : row)
        if (!(input >> value) || !std::isfinite(value))
          return false;
    std::istringstream gains(amplifier);
    for (double &scale : uv_per_v_per_count) {
      double gain_times_excitation;
      if (!(gains >> gain_times_excitation) ||
          !std::isfinite(gain_times_excitation) || gain_times_excitation <= 0)
        return false;
      scale = 1.28 / gain_times_excitation; // ±10 V Extended Range, µV/count.
    }

    domain = ecrt_master_create_domain(master);
    slave = ecrt_master_slave_config(master, 0, position, vendor, product);
    // Single-sample PDOs run on the bus period. A zero SYNC1 interval
    // makes both events coincident and keeps IgH's startup grid at 1 ms.
    if (!domain || !slave ||
        ecrt_slave_config_dc(slave, 0x0700, cycle_ns, sync0_shift_ns, 0, 0))
      return false;

    // Keep the fixed SM3 maps. Read bipolar amplifier outputs with IEPE bias
    // off.
    constexpr uint16_t bipolar_10v = 97;
    for (unsigned i = 0; i < channel_field.size(); ++i) {
      const uint16_t settings = 0x8000 + 16 * i;
      if (ecrt_slave_config_sdo8(slave, settings, 0x07, 0) ||
          ecrt_slave_config_sdo16(slave, settings, 0x01, bipolar_10v) ||
          ecrt_slave_config_sdo16(slave, settings, 0x03, 0) ||
          ecrt_slave_config_sdo16(slave, settings, 0x2e, 0))
        return false;
    }
    // The fourth channel is part of the terminal's fixed cyclic map.
    // Capture it without changing the three-channel wrench calculation.
    const auto channel_count = capture ? sample.size() : channel_field.size();
    for (unsigned i = 0; i < channel_count; ++i) {
      const uint16_t object = 0x6000 + 16 * i;
      const int header =
          ecrt_slave_config_reg_pdo_entry(slave, object, 1, domain, nullptr);
      const int value = ecrt_slave_config_reg_pdo_entry(slave, object + 1, 1,
                                                        domain, nullptr);
      if (header < 0 || value != header + 4)
        return false;
      status[i] = header;
      sample[i] = value;
    }
    if (capture) {
      // Live ELM3604-0002 rev 0x00130002 SM3 assignment contains 0x1a10.
      // Use its default fixed map and leave the terminal's assignments alone.
      timestamp_lo =
          ecrt_slave_config_reg_pdo_entry(slave, 0x6005, 1, domain, nullptr);
      timestamp_hi =
          ecrt_slave_config_reg_pdo_entry(slave, 0x6005, 2, domain, nullptr);
    }
    return true;
  }

  void clear() {
    left.fill(0);
    previous_counter.fill(-1);
    valid = 0;
  }

  void read(bool bus_ok, bool profile) {
    if (profile) {
      wkc = wc_state = NAN;
      operational = 0;
      timestamp = {};
      headers.fill(NAN);
      counter_delta.fill(NAN);
      raw_counts.fill(NAN);
    }
    ec_domain_state_t working_counter{};
    ec_slave_config_state_t state{};
    const bool domain_ok = !ecrt_domain_process(domain) && bus_ok &&
                           !ecrt_domain_state(domain, &working_counter);
    const bool slave_ok =
        domain_ok && (profile || working_counter.wc_state == EC_WC_COMPLETE) &&
        !ecrt_slave_config_state(slave, &state);
    if (profile && domain_ok) {
      wkc = working_counter.working_counter;
      wc_state = working_counter.wc_state;
      operational = slave_ok && state.operational;
    }
    if (!slave_ok || working_counter.wc_state != EC_WC_COMPLETE ||
        !state.operational) {
      clear();
      return;
    }
    if (profile && timestamp_lo >= 0 && timestamp_hi >= 0) {
      timestamp.lo = pdo::read_u32(data + timestamp_lo);
      timestamp.hi = pdo::read_u32(data + timestamp_hi);
    }
    bool fresh = true;
    std::array<double, 6> signals{};
    const auto channel_count = profile ? sample.size() : channel_field.size();
    for (unsigned i = 0; i < channel_count; ++i) {
      const uint16_t header = pdo::read_u16(data + status[i]);
      const int counter = header >> 14;
      const auto counts = pdo::read_s32(data + sample[i]);
      if (profile) {
        headers[i] = header;
        raw_counts[i] = counts;
        if (previous_counter[i] >= 0)
          counter_delta[i] = (counter + 4 - previous_counter[i]) % 4;
      }
      if (i >= channel_field.size()) {
        previous_counter[i] = counter;
        continue;
      }
      // Bit 12 announces a new diagnostic message, independently of PDO
      // validity.
      fresh &= previous_counter[i] >= 0 && counter != previous_counter[i] &&
               (header & 0xff) == 1 && !(header & 0x2700);
      previous_counter[i] = counter;
      signals[channel_field[i]] = counts * uv_per_v_per_count[i];
    }
    for (unsigned row = 0; row < left.size(); ++row) {
      left[row] = 0;
      for (unsigned col = 0; col < signals.size(); ++col)
        left[row] += matrix[row][col] * signals[col];
    }
    valid = fresh;
  }

  template <class Binding> void export_states(std::vector<Binding> &states) {
    for (unsigned i = 0; i < fields.size(); ++i)
      states.emplace_back("left_force_plate", fields[i], &left[i]);
    states.emplace_back("left_force_plate", "live_mask", &left_mask);
    states.emplace_back("left_force_plate", "valid", &valid);
  }
};
} // namespace riser_hardware
