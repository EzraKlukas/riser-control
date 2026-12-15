#pragma once

#include "cycle_profile.hpp"
#include "pdo_access.hpp"
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace riser_hardware {

enum class FieldTerminalType { Ed3078, Ed4072, El2124 };

struct FieldTerminal {
  static constexpr uint32_t vendor = 2;
  static constexpr uint32_t ed3078 = 0x0c061052;
  static constexpr uint32_t ed4072 = 0x0fe81052;
  static constexpr uint32_t el2124 = 0x084c3052;

  struct Channel {
    std::string value_name, status_name, command_name, command_key;
    unsigned value_offset = 0, status_offset = 0, bit = 0;
    double value = NAN, status = NAN, command = 0.;
    bool claimed = false;
  };
  std::string name;
  unsigned position;
  FieldTerminalType type;
  uint32_t product;
  std::vector<Channel> channels;
  double pdo_valid = 0., output_fault = 0.;
  ec_domain_t *domain = nullptr;
  ec_slave_config_t *slave = nullptr;
  uint8_t *data = nullptr;

  FieldTerminal(std::string label, unsigned ring, FieldTerminalType kind)
      : name(std::move(label)), position(ring), type(kind),
        product(kind == FieldTerminalType::Ed3078   ? ed3078
                : kind == FieldTerminalType::Ed4072 ? ed4072
                                                    : el2124),
        channels(kind == FieldTerminalType::Ed3078   ? 8
                 : kind == FieldTerminalType::Ed4072 ? 2
                                                     : 4) {
    if (!has_outputs())
      return;
    for (size_t i = 0; i < channels.size(); ++i) {
      auto &channel = channels[i];
      channel.command_name = "output_" + std::to_string(i + 1);
      channel.value_name = channel.command_name + "_sent";
      if (type == FieldTerminalType::Ed4072) {
        channel.status_name = channel.command_name + "_status";
        channel.command_name += "_v";
        channel.value_name += "_v";
      }
      channel.command_key = name + "/" + channel.command_name;
    }
  }

  bool has_outputs() const { return type != FieldTerminalType::Ed3078; }

  unsigned register_entry(uint16_t object, uint8_t subindex,
                          unsigned *bit = nullptr) {
    const int offset =
        ecrt_slave_config_reg_pdo_entry(slave, object, subindex, domain, bit);
    if (offset < 0)
      throw std::runtime_error("Cannot register PDO for " + name);
    return static_cast<unsigned>(offset);
  }

  void configure(ec_master_t *master) {
    domain = ecrt_master_create_domain(master);
    slave = ecrt_master_slave_config(master, 0, position, vendor, product);
    if (!domain || !slave)
      throw std::runtime_error("Cannot configure " + name);
    if (has_outputs()) {
      // 100 microsecond watchdog ticks, 100 ms process-data watchdog.
      constexpr uint16_t watchdog_divider = 2498;
      constexpr uint16_t watchdog_ticks = 1000;
      const uint8_t output_sm = type == FieldTerminalType::Ed4072 ? 2 : 0;
      if (ecrt_slave_config_sync_manager(slave, output_sm, EC_DIR_OUTPUT,
                                         EC_WD_ENABLE) ||
          ecrt_slave_config_watchdog(slave, watchdog_divider, watchdog_ticks))
        throw std::runtime_error("Cannot configure output watchdog for " +
                                 name);
    }
    // Keep the installed assignment and validate the entries and alignment.
    for (size_t i = 0; i < channels.size(); ++i) {
      auto &channel = channels[i];
      const uint16_t input = 0x6000 + 0x10 * i;
      const uint16_t output = 0x7000 + 0x10 * i;
      if (type == FieldTerminalType::Ed3078) {
        channel.status_offset = register_entry(input, 1, &channel.bit);
        channel.value_offset = register_entry(input, 0x13);
        if (channel.bit != 0 ||
            channel.value_offset != channel.status_offset + 2)
          throw std::runtime_error("Expected ED3078 standard Real32 PDO: " +
                                   name);
        const uint16_t settings = 0x8000 + 0x10 * i;
        constexpr uint16_t bipolar_10v = 2;
        if (ecrt_slave_config_sdo16(slave, settings + 0x0d, 0x11, bipolar_10v) ||
            ecrt_slave_config_sdo8(slave, settings, 0x01, 0))
          throw std::runtime_error("Cannot configure voltage input for " + name);
      } else if (type == FieldTerminalType::Ed4072) {
        channel.status_offset = register_entry(input, 2, &channel.bit);
        channel.value_offset = register_entry(output, 0x13);
        if (channel.bit != 1)
          throw std::runtime_error("Expected ED4072 status PDO: " + name);
        const uint16_t settings = 0x8000 + 0x10 * i;
        const uint16_t real_settings = settings + 0x0d;
        // Establish volts and the zero watchdog substitute used by this
        // interface.
        if (ecrt_slave_config_sdo16(slave, real_settings, 0x11, 2) ||
            ecrt_slave_config_sdo8(slave, settings, 0x01, 0) ||
            ecrt_slave_config_sdo8(slave, settings, 0x05, 0) ||
            ecrt_slave_config_sdo32(slave, real_settings, 0x1a, 0))
          throw std::runtime_error(
              "Cannot configure bipolar voltage and watchdog for " + name);
      } else {
        channel.value_offset = register_entry(output, 1, &channel.bit);
      }
    }
  }

  void reset() {
    pdo_valid = output_fault = 0.;
    for (auto &channel : channels) {
      channel.value = channel.status = NAN;
      channel.command = 0.;
      channel.claimed = false;
    }
  }

  void lost_frame() {
    if (has_outputs() && pdo_valid)
      output_fault = 1.;
    pdo_valid = 0.;
    for (auto &channel : channels)
      channel.value = channel.status = NAN;
  }

  void read(bool received) {
    ec_domain_state_t domain_state{};
    ec_slave_config_state_t slave_state{};
    if (ecrt_domain_process(domain) || !received ||
        ecrt_domain_state(domain, &domain_state) ||
        domain_state.wc_state != EC_WC_COMPLETE ||
        ecrt_slave_config_state(slave, &slave_state) ||
        !slave_state.operational) {
      lost_frame();
      return;
    }
    pdo_valid = 1.;
    if (type == FieldTerminalType::El2124)
      return;
    for (auto &channel : channels) {
      const auto word = pdo::read_u16(data + channel.status_offset);
      channel.status = word;
      if (type == FieldTerminalType::Ed3078) {
        const auto raw = pdo::read_u32(data + channel.value_offset);
        const float value = std::bit_cast<float>(raw);
        // Underrange, overrange, channel error and invalid TxPDO samples.
        constexpr uint16_t invalid = 0x4043;
        channel.value = !(word & invalid) && std::isfinite(value) ? value : NAN;
      }
    }
  }

  bool valid_command(const Channel &channel) const {
    if (type == FieldTerminalType::El2124)
      return channel.command == 0. || channel.command == 1.;
    return std::isfinite(channel.command) && std::abs(channel.command) <= 10.;
  }

  void stage(bool permitted) {
    if (!has_outputs())
      return;
    // Overload, underrange, overrange, warning (including missing field
    // supply), or error. A restored field supply must not restart a command.
    constexpr uint16_t invalid_output_status = 0x006e;
    if (permitted && pdo_valid &&
        std::any_of(channels.begin(), channels.end(), [&](const auto &channel) {
          return channel.claimed && (!valid_command(channel) ||
                                     (type == FieldTerminalType::Ed4072 &&
                                      (static_cast<uint16_t>(channel.status) &
                                       invalid_output_status)));
        }))
      output_fault = 1.;
    for (auto &channel : channels) {
      const double value =
          permitted && pdo_valid && !output_fault && channel.claimed
              ? channel.command
              : 0.;
      if (type == FieldTerminalType::El2124)
        EC_WRITE_BIT(data + channel.value_offset, channel.bit, value != 0.);
      else
        pdo::write_u32(data + channel.value_offset,
                       std::bit_cast<uint32_t>(static_cast<float>(value)));
      channel.value =
          type == FieldTerminalType::Ed4072 ? static_cast<float>(value) : value;
    }
  }

  void switch_commands(const std::vector<std::string> &start,
                       const std::vector<std::string> &stop) {
    if (!has_outputs())
      return;
    for (auto &channel : channels) {
      if (std::find(stop.begin(), stop.end(), channel.command_key) !=
          stop.end())
        channel.claimed = false;
      if (std::find(start.begin(), start.end(), channel.command_key) !=
          start.end()) {
        channel.command = 0.;
        channel.claimed = true;
      }
    }
  }

  template <class Binding> void export_states(std::vector<Binding> &result) {
    if (!has_outputs())
      return;
    result.emplace_back(name, "pdo_valid", &pdo_valid);
    result.emplace_back(name, "output_fault", &output_fault);
    for (auto &channel : channels) {
      result.emplace_back(name, channel.value_name, &channel.value);
    }
    for (auto &channel : channels) {
      if (!channel.status_name.empty())
        result.emplace_back(name, channel.status_name, &channel.status);
    }
  }

  template <class Binding> void export_commands(std::vector<Binding> &result) {
    if (has_outputs())
      for (auto &channel : channels)
        result.emplace_back(name, channel.command_name, &channel.command);
  }

  void bind_capture(std::vector<StateBinding> &result) const {
    if (!has_outputs())
      return;
    for (const auto &channel : channels) {
      const auto output = std::find_if(
          result.begin(), result.end(), [&](const auto &binding) {
            return binding.value == &channel.value;
          });
      if (output != result.end())
        output->phase = CapturePhase::Send;
      result.emplace_back(name, channel.command_name + "_request",
                          &channel.command, CapturePhase::Command);
    }
  }
};
} // namespace riser_hardware
