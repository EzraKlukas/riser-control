#pragma once
#include "pdo_access.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <ecrt.h>
#include <hardware_interface/handle.hpp>
#include <rclcpp/logging.hpp>
#include <riser_hardware/csv_logic.hpp>
#include <string>
#include <vector>

namespace riser_hardware {
struct G5Axis {
  static constexpr int8_t kCsvMode = 9;
  enum PdoCommand { ControlwordRequest, ModeRequest, TorqueOffsetNm };
  inline static constexpr std::array pdo_commands{
      "controlword_request", "mode_request", "torque_offset_nm"};
  std::array<std::string, pdo_commands.size()> pdo_command_keys;
  std::array<double, pdo_commands.size()> pdo_command_values{};
  std::array<bool, pdo_commands.size()> pdo_command_claimed{};
  bool servo_inhibited = false;
  ec_slave_config_t *slave_ = nullptr;
  std::string name, key, midpoint_key;
  double rated_torque = NAN;
  double speed_limit = 0.;
  double position_scale = 0., velocity_scale = 0.;
  unsigned torque_offset{}, fault_offset{};
  unsigned cw_ = 0, target_ = 0, mode_ = 0, torque_offset_cmd_ = 0, dio_ = 0,
           sw_ = 0, pos_ = 0, vel_ = 0, display_ = 0;
  double position_ = NAN, velocity_ = NAN, command_ = NAN, ready_ = 0,
         reverse_limit_ = NAN, forward_limit_ = NAN;
  struct TorqueAngleRelationship {
    // Descending powers of the actuator position in metres. Output in N·m.
    std::array<double, 4> fwd_coeff_{}, rev_coeff_{};
    double torque_offset_nm(double position_m, bool forward) const {
      const auto &c = forward ? fwd_coeff_ : rev_coeff_;
      return ((c[0] * position_m + c[1]) * position_m + c[2]) * position_m +
             c[3];
    }
  };
  TorqueAngleRelationship torque_angle_rel{};
  int torque_direction_ = 0;
  double calibration_midpoint = NAN, calibration_half_travel = 0;
  double virtual_half_travel = 0., virtual_position = 0., virtual_velocity = 0.;
  bool calibrating = false;
  double digital_inputs = NAN, feedback_valid = 0, statusword = NAN,
         controlword = NAN, operating_mode = NAN, fault_code = NAN,
         torque_raw = NAN, torque_nm = NAN, brake_request = NAN,
         unknown_output = NAN, unknown_brake = NAN, discovered = 0,
         host_fault = 0;
  double position_counts = NAN, velocity_counts_s = NAN,
         target_velocity_counts_s = NAN, commanded_mode = NAN,
         torque_offset_raw = NAN;
  CsvGuard guard_;
  bool claimed_ = false, limit_blocked = false;
  struct CommissioningStats {
    uint64_t op_cycles = 0, incomplete = 0, enabled = 0, faulted = 0;
    uint64_t op_exits = 0, preop_cycles = 0;
    uint64_t incomplete_wkc[4]{};
    uint64_t first_incomplete = 0, last_incomplete = 0, longest_burst = 0;
    uint64_t burst = 0;
    int32_t min_position = INT32_MAX, max_position = INT32_MIN;
    int64_t max_interval_ns = 0;
    bool was_operational = false;
  } stats_;

  void configure_pdos(ec_domain_t *domain_, uint32_t cycle_ns, uint32_t shift) {
    // Custom CSV maps using the rotary ESI's variable mapping objects.
    ec_pdo_entry_info_t rx[] = {
        {0x6040, 0, 16}, {0x60ff, 0, 32}, {0x6060, 0, 8}, {0x60b2, 0, 16}};
    ec_pdo_entry_info_t tx[] = {
        {0x6041, 0, 16}, {0x6064, 0, 32}, {0x606c, 0, 32}, {0x6061, 0, 8},
        {0x60fd, 0, 32}, {0x6077, 0, 16}, {0x603f, 0, 16}};
    ec_pdo_info_t pdos[] = {{0x1600, 4, rx}, {0x1a00, 7, tx}};
    ec_sync_info_t syncs[] = {
        {0, EC_DIR_OUTPUT, 0, nullptr, EC_WD_DISABLE},
        {1, EC_DIR_INPUT, 0, nullptr, EC_WD_DISABLE},
        {2, EC_DIR_OUTPUT, 1, &pdos[0], EC_WD_ENABLE},
        {3, EC_DIR_INPUT, 1, &pdos[1], EC_WD_DISABLE},
        {0xff, EC_DIR_INVALID, 0, nullptr, EC_WD_DEFAULT}};
    if (ecrt_slave_config_pdos(slave_, EC_END, syncs))
      throw std::runtime_error("PDO configuration failed");
    auto reg = [&](uint16_t index, unsigned &offset) {
      const int result =
          ecrt_slave_config_reg_pdo_entry(slave_, index, 0, domain_, nullptr);
      if (result < 0)
        throw std::runtime_error("PDO registration failed");
      offset = static_cast<unsigned>(result);
    };
    reg(0x6077, torque_offset);
    reg(0x603f, fault_offset);
    reg(0x6040, cw_);
    reg(0x60b2, torque_offset_cmd_);
    reg(0x60ff, target_);
    reg(0x6060, mode_);
    reg(0x60fd, dio_);
    reg(0x6041, sw_);
    reg(0x6064, pos_);
    reg(0x606c, vel_);
    reg(0x6061, display_);
    if (ecrt_slave_config_dc(slave_, 0x0300, cycle_ns, shift, 0, 0))
      throw std::runtime_error("DC configuration failed");
  }
  void read(uint8_t *data_, bool io_ok, const ec_slave_config_state_t &slave,
            const ec_domain_state_t &domain,
            std::chrono::steady_clock::duration interval, double dt,
            uint32_t cycle_ns_, bool commissioning_disabled_,
            double position_scale_, double velocity_scale_,
            double speed_limit_) {
    if (!io_ok)
      guard_.trip();
    const bool healthy =
        io_ok && domain.wc_state == EC_WC_COMPLETE && slave.operational;
    feedback_valid = healthy;
    if (healthy) {
      position_counts = pdo::read_s32(data_ + pos_);
      velocity_counts_s = pdo::read_s32(data_ + vel_);
      position_ = position_counts / position_scale_;
      velocity_ = velocity_counts_s / velocity_scale_;
      const uint32_t inputs = pdo::read_u32(data_ + dio_);
      reverse_limit_ = (inputs & (1u << 0)) != 0; // NOT, CN1 pin 8
      forward_limit_ = (inputs & (1u << 1)) != 0; // POT, CN1 pin 7
      digital_inputs = inputs;
      torque_raw = pdo::read_s16(data_ + torque_offset);
      torque_nm = torque_raw * rated_torque / 1000.;
      fault_code = pdo::read_u16(data_ + fault_offset);
      statusword = pdo::read_u16(data_ + sw_);
      operating_mode = EC_READ_S8(data_ + display_);
    } else {
      position_counts = velocity_counts_s = NAN;
    }
    const Feedback feedback{healthy, position_, velocity_,
                            pdo::read_u16(data_ + sw_),
                            EC_READ_S8(data_ + display_)};
    if (commissioning_disabled_) {
      if (slave.operational) {
        ++stats_.op_cycles;
        if (!healthy) {
          if (stats_.incomplete++ == 0)
            stats_.first_incomplete = stats_.op_cycles;
          stats_.last_incomplete = stats_.op_cycles;
          ++stats_.incomplete_wkc[std::min(domain.working_counter, 3U)];
          stats_.longest_burst = std::max(stats_.longest_burst, ++stats_.burst);
        } else {
          stats_.burst = 0;
        }
        stats_.max_interval_ns = std::max(
            stats_.max_interval_ns,
            std::chrono::duration_cast<std::chrono::nanoseconds>(interval)
                .count());
        if (healthy) {
          stats_.enabled += (feedback.status & 0x0004) != 0;
          stats_.faulted += (feedback.status & 0x0008) != 0;
          const auto position = pdo::read_s32(data_ + pos_);
          stats_.min_position = std::min(stats_.min_position, position);
          stats_.max_position = std::max(stats_.max_position, position);
        }
      } else if (stats_.was_operational) {
        ++stats_.op_exits;
        stats_.burst = 0;
      }
      if (stats_.op_cycles && slave.al_state == 2)
        ++stats_.preop_cycles;
      stats_.was_operational = slave.operational;
    }
    ready_ = guard_.observe(feedback, dt, cycle_ns_ * 1e-9, speed_limit_,
                            !commissioning_disabled_ && !servo_inhibited);
    if (commissioning_disabled_) {
      if (healthy && (feedback.status & 0x0004))
        guard_.trip();
      ready_ = ready_ && !guard_.fault() ? 2. : 0.;
      velocity_ = ready_ ? virtual_velocity : 0.;
      const bool physical_reverse = healthy && reverse_limit_ != 0.;
      const bool physical_forward = healthy && forward_limit_ != 0.;
      if ((velocity_ < 0 && physical_reverse) ||
          (velocity_ > 0 && physical_forward))
        velocity_ = 0.;
      if (ready_)
        virtual_position =
            std::clamp(virtual_position + velocity_ * dt, -virtual_half_travel,
                       virtual_half_travel);
      position_ = virtual_position;
      reverse_limit_ = physical_reverse || position_ <= -virtual_half_travel;
      forward_limit_ = physical_forward || position_ >= virtual_half_travel;
      if ((velocity_ < 0 && reverse_limit_) ||
          (velocity_ > 0 && forward_limit_))
        velocity_ = 0.;
    }
    host_fault = guard_.reason();
  }

  void stage(uint8_t *data_, bool disabled, bool stopping, double speed_limit,
             double scale) {
    const double command = claimed_ ? command_ : 0.;
    if (claimed_ && !safe_velocity(command, speed_limit, scale))
      guard_.trip();
    const bool can_request = !disabled && !stopping;
    if (can_request && pdo_command_claimed[ControlwordRequest]) {
      const double word = pdo_command_values[ControlwordRequest];
      servo_inhibited = word != 0x000f;
      if (word != 0x000f && word != kShutdownWord)
        guard_.trip();
    }
    if (can_request && pdo_command_claimed[ModeRequest] &&
        pdo_command_values[ModeRequest] != kCsvMode)
      guard_.trip();
    const bool torque_override =
        can_request && pdo_command_claimed[TorqueOffsetNm];
    const double requested_torque = pdo_command_values[TorqueOffsetNm];
    if (torque_override && (!std::isfinite(requested_torque) ||
                            std::abs(requested_torque) > rated_torque))
      guard_.trip();
    const bool enabled =
        can_request && !servo_inhibited && ready_ >= 1 && !guard_.fault();
    if (command == 0)
      limit_blocked = false;
    if ((command > 0 && forward_limit_ != 0) ||
        (command < 0 && reverse_limit_ != 0))
      limit_blocked = true;
    if (disabled) {
      // The command only drives local feedback.
      pdo::write_u16(data_ + cw_, 0);
      pdo::write_s32(data_ + target_, 0);
      EC_WRITE_S8(data_ + mode_, kCsvMode);
      pdo::write_s16(data_ + torque_offset_cmd_, 0);
      virtual_velocity =
          !stopping && ready_ == 2 && !limit_blocked && !guard_.fault()
              ? std::llround(command * scale) / scale
              : 0.;
      return;
    }
    const uint16_t word =
        control_word(pdo::read_u16(data_ + sw_), enabled, guard_.fault());
    const int32_t target =
        enabled && ready_ == 2 && !limit_blocked
            ? static_cast<int32_t>(std::llround(command * scale))
            : 0;
    const bool torque_enabled =
        claimed_ && enabled && ready_ == 2 && feedback_valid == 1.;
    if (torque_enabled) {
      if (target != 0)
        torque_direction_ = target > 0 ? 1 : -1;
      // With no approach history, a single asserted switch gives the direction.
      else if (torque_direction_ == 0)
        torque_direction_ = (forward_limit_ == 1.) - (reverse_limit_ == 1.);
    }

    int16_t torque_offset_permille = 0;
    if (torque_enabled && torque_override) {
      if (!calibrating && target != 0)
        torque_offset_permille = static_cast<int16_t>(
            std::lround(1000. * (requested_torque / rated_torque)));
    } else if (torque_enabled && torque_direction_ != 0) {
      const bool position_known =
          !calibrating && std::isfinite(calibration_midpoint) &&
          valid_scale(calibration_half_travel) && std::isfinite(position_);
      const double offset_nm = torque_angle_rel.torque_offset_nm(
          position_known ? position_ : 0., torque_direction_ > 0);
      if (std::isfinite(offset_nm)) {
        // Bound feed-forward to rated torque before encoding signed 0x60B2.
        const double rated_fraction =
            std::clamp(offset_nm / rated_torque, -1., 1.);
        torque_offset_permille =
            static_cast<int16_t>(std::lround(1000. * rated_fraction));
      }
    }
    pdo::write_u16(data_ + cw_, word);
    pdo::write_s32(data_ + target_, target);
    EC_WRITE_S8(data_ + mode_, kCsvMode);
    pdo::write_s16(data_ + torque_offset_cmd_, torque_offset_permille);
  }
  void record_sent(const uint8_t *data, bool sent) {
    if (!sent) {
      controlword = brake_request = target_velocity_counts_s = commanded_mode =
          torque_offset_raw = NAN;
      return;
    }
    controlword = pdo::read_u16(data + cw_);
    // The drive sequences its brake output internally.
    brake_request = controlword == 0x000f;
    target_velocity_counts_s = pdo::read_s32(data + target_);
    commanded_mode = EC_READ_S8(data + mode_);
    torque_offset_raw = pdo::read_s16(data + torque_offset_cmd_);
  }
  void switch_pdo_claims(const std::vector<std::string> &start,
                         const std::vector<std::string> &stop) {
    constexpr std::array<double, pdo_commands.size()> initial{
        kShutdownWord, kCsvMode, 0.};
    for (size_t i = 0; i < pdo_commands.size(); ++i) {
      const auto &key = pdo_command_keys[i];
      if (std::find(stop.begin(), stop.end(), key) != stop.end())
        pdo_command_claimed[i] = false;
      if (std::find(start.begin(), start.end(), key) != start.end()) {
        pdo_command_values[i] = initial[i];
        pdo_command_claimed[i] = true;
      }
    }
  }
  template <class Binding> void export_commands(std::vector<Binding> &result) {
    result.emplace_back(name, "velocity", &command_);
    result.emplace_back(name, "calibration_midpoint", &calibration_midpoint);
    result.emplace_back(name, "calibration_half_travel", &calibration_half_travel);
    for (size_t i = 0; i < pdo_commands.size(); ++i)
      result.emplace_back(name, pdo_commands[i], &pdo_command_values[i]);
  }
  template <class Binding> void export_states(std::vector<Binding> &result) {
    result.emplace_back(name, "position", &position_);
    result.emplace_back(name, "velocity", &velocity_);
    result.emplace_back(name, "ready", &ready_);
    result.emplace_back(name, "reverse_limit", &reverse_limit_);
    result.emplace_back(name, "forward_limit", &forward_limit_);
    result.emplace_back(name, "digital_inputs", &digital_inputs);
    result.emplace_back(name, "feedback_valid", &feedback_valid);
    result.emplace_back(name, "statusword", &statusword);
    result.emplace_back(name, "controlword", &controlword);
    result.emplace_back(name, "operating_mode", &operating_mode);
    result.emplace_back(name, "fault_code", &fault_code);
    result.emplace_back(name, "torque_raw", &torque_raw);
    result.emplace_back(name, "torque_nm", &torque_nm);
    result.emplace_back(name, "brake_release_request", &brake_request);
    result.emplace_back(name, "brake_output_feedback", &unknown_output);
    result.emplace_back(name, "physical_brake", &unknown_brake);
    result.emplace_back(name, "discovered", &discovered);
    result.emplace_back(name, "host_fault", &host_fault);
    result.emplace_back(name, "position_counts", &position_counts);
    result.emplace_back(name, "velocity_counts_s", &velocity_counts_s);
    result.emplace_back(name, "target_velocity_counts_s", &target_velocity_counts_s);
    result.emplace_back(name, "commanded_mode", &commanded_mode);
    result.emplace_back(name, "torque_offset_raw", &torque_offset_raw);
  }
  void summary() {
    const auto log = rclcpp::get_logger(name);
    RCLCPP_INFO(
        log,
        "Disabled PDO summary: OP=%" PRIu64 " incomplete=%" PRIu64
        " enabled=%" PRIu64 " faulted=%" PRIu64 " OP_exits=%" PRIu64
        " PREOP_tail=%" PRIu64 " position=[%d,%d] max_interval_ns=%" PRId64,
        stats_.op_cycles, stats_.incomplete, stats_.enabled, stats_.faulted,
        stats_.op_exits, stats_.preop_cycles, stats_.min_position,
        stats_.max_position, stats_.max_interval_ns);
    RCLCPP_INFO(log,
                "Incomplete OP detail: WKC 0=%" PRIu64 " 1=%" PRIu64
                " 2=%" PRIu64 " other=%" PRIu64 " first=%" PRIu64
                " last=%" PRIu64 " longest_burst=%" PRIu64,
                stats_.incomplete_wkc[0], stats_.incomplete_wkc[1],
                stats_.incomplete_wkc[2], stats_.incomplete_wkc[3],
                stats_.first_incomplete, stats_.last_incomplete,
                stats_.longest_burst);
  }
};
} // namespace riser_hardware
