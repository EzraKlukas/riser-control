#include "controller_timing.hpp"
#include "cycle_profile.hpp"
#include "dc_profile.hpp"
#include "el1124.hpp"
#include "elm3604.hpp"
#include "field_terminal.hpp"
#include "force_plate.hpp"
#include "g5_axis.hpp"
#include "lateral_pair.hpp"
#include "pdo_access.hpp"
#include "pitch_transmission.hpp"
#include "plot_telemetry.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cinttypes>
#include <ecrt.h>
#include <hardware_interface/system_interface.hpp>
#include <mutex>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <riser_hardware/csv_logic.hpp>
#include <riser_hardware/g5_topology.hpp>
#include <riser_kinematics/command_mode.hpp>
#include <set>
#include <sstream>
#include <std_srvs/srv/trigger.hpp>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace riser_hardware {
namespace {
constexpr char kMl[] = "ml_angle";
constexpr unsigned MlCommand = 4;
constexpr unsigned kDisabledConfirmationCycles = 5;
constexpr int kMotorWriteErrors =
    0b10111; // Exclude the ELM queue and timing bits.
constexpr int kLateWrite = 1 << 5;

unsigned lateral_commands(const std::vector<std::string> &keys) {
  unsigned modes = 0;
  for (const auto &key : keys) {
    if (key == "torso_motor/velocity")
      modes |= 1;
    else if (key == "hip_motor/velocity")
      modes |= 2;
    else if (key == "ml_angle/velocity")
      modes |= MlCommand;
  }
  return modes;
}

} // namespace

enum PitchCommand : unsigned {
  Linear = 1,
  PitchPosition = 2,
  PitchVelocity = 4
};

struct PitchJoint {
  std::string name, motor, prefix, position_key, velocity_key;
  riser_kinematics::AxisIndex geometry;
  double angle_sign;
  G5Axis *drive = nullptr;
  PitchTransmission transmission;
  bool declared = false, position_command = false, velocity_command = false;
  std::atomic<bool> valid{false};
  std::atomic<unsigned> claim{0};
  double captured_claim = 0;

  PitchJoint(const char *joint, const char *carriage,
             const char *parameter_prefix, riser_kinematics::AxisIndex axis,
             double sign)
      : name(joint), motor(carriage), prefix(parameter_prefix),
        position_key(name + "/position"), velocity_key(name + "/velocity"),
        geometry(axis), angle_sign(sign) {}

  unsigned claims(const std::vector<std::string> &keys) const {
    unsigned modes = 0;
    for (const auto &key : keys) {
      if (key == drive->key)
        modes |= Linear;
      else if (key == position_key)
        modes |= PitchPosition;
      else if (key == velocity_key)
        modes |= PitchVelocity;
    }
    return modes;
  }

  void invalidate() {
    transmission.read(false, 0., 0.);
    valid = false;
  }
};

class RiserSystem final : public hardware_interface::SystemInterface {
  using Clock = std::chrono::steady_clock;
  ec_master_t *master_ = nullptr;
  ec_domain_t *domain_ = nullptr;
  uint8_t *data_ = nullptr;
  std::vector<G5Axis> axes_;
  PitchJoint pitch_joints_[2]{{"foot_plate_pitch", "bottom_motor", "footplate",
                               riser_kinematics::FootPitch,
                               riser_kinematics::kFootPitchMechanismSign},
                              {"backboard_pitch", "top_motor", "backboard",
                               riser_kinematics::FramePitch, 1.}};
  double read_time_s_ = NAN, read_time_monotonic_s_ = NAN;
  Clock::time_point epoch_{}, send_deadline_ = Clock::time_point::min();
  rclcpp::Clock acquisition_clock_{RCL_SYSTEM_TIME};
  LateralPair ml_;
  bool has_ml_ = false;
  std::atomic<bool> ml_valid_{false};
  std::atomic<unsigned> lateral_claim_{0};
  Elm3604 elm_;
  std::string elm_name_;
  uint32_t elm_position_ = 0;
  std::vector<El1124> digital_;
  std::vector<FieldTerminal> field_terminals_;
  El1124 *button_terminal_ = nullptr;
  bool force_plates_ = false;
  ForcePlate left_plate_{"left_force_plate"}, right_plate_{"right_force_plate"};
  const FieldTerminal *primary_plate_input_ = nullptr;
  const FieldTerminal *secondary_plate_input_ = nullptr;
  int coupler_position_ = -1;
  std::vector<double> excluded_discovered_;
  double position_scale_ = 0, velocity_scale_ = 0, speed_limit_ = 0;
  uint32_t cycle_ns_ = 1000000;
  std::atomic<bool> active_{false};
  bool commissioning_disabled_ = true;
  std::atomic<bool> shutdown_requested_{false}, shutdown_confirmed_{false};
  unsigned disabled_cycles_ = 0;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr shutdown_service_;
  CycleProfile profile_;
  PlotTelemetry telemetry_;
  rclcpp::Time plot_stamp_{0, 0, RCL_SYSTEM_TIME};
  bool plot_due_ = false;
  DcProfile dc_profile_;
  ControllerTiming controller_timing_;
  double controller_timing_available_ = 0;
  uint64_t send_sequence_ = 0;
  double receive_sequence_ = NAN, staged_sequence_ = NAN;
  double app_time_offset_ns_ = NAN, ref_sync_offset_ns_ = NAN;
  double send_call_offset_ns_ = NAN;
  std::mutex capture_mutex_;
  std::string capture_directory_, capture_path_;
  using Trigger = std_srvs::srv::Trigger;
  rclcpp::Service<Trigger>::SharedPtr capture_start_, capture_stop_,
      capture_status_;
  std::vector<double> wrench_capture_;
  const hardware_interface::ComponentInfo *wrench_gpio_ = nullptr;
  double wrench_capture_active_ = 0.;
  struct DriveCapture {
    double velocity_claimed = 0, calibrating = 0, limit_blocked = 0;
    double controlword = NAN, target_velocity = NAN, mode = NAN,
           torque_offset = NAN;
  };
  std::array<DriveCapture, 4> drive_capture_;
  double ml_claim_ = 0, recording_shutdown_ = 0;
  double motor_wkc_ = NAN, motor_wc_state_ = NAN, read_errors_ = 0;
  std::array<double, 4> slave_al_state_{};
  Clock::time_point last_{};
  double number(const std::string &key) {
    const auto &s = info_.hardware_parameters.at(key);
    size_t end = 0;
    double v = std::stod(s, &end);
    if (end != s.size() || !std::isfinite(v))
      throw std::invalid_argument(key);
    return v;
  }
  std::array<double, 4> torque_coefficients(const std::string &key) {
    const auto parameter = info_.hardware_parameters.find(key);
    if (parameter == info_.hardware_parameters.end())
      return {};
    std::istringstream input(parameter->second);
    std::array<double, 4> coefficients{};
    for (double &coefficient : coefficients)
      if (!(input >> coefficient) || !std::isfinite(coefficient))
        throw std::invalid_argument(key +
                                    " must contain four finite coefficients");
    if (!(input >> std::ws).eof())
      throw std::invalid_argument(key +
                                  " must contain four finite coefficients");
    return coefficients;
  }
  static uint32_t parse_integer(const std::string &s) {
    size_t end = 0;
    if (s.empty() || s.front() < '0' || s.front() > '9')
      throw std::invalid_argument("Invalid unsigned integer: " + s);
    const auto v = std::stoul(s, &end, 0);
    if (end != s.size() || v > UINT32_MAX)
      throw std::invalid_argument("Invalid unsigned integer: " + s);
    return static_cast<uint32_t>(v);
  }
  uint32_t integer(const std::string &key) const {
    return parse_integer(info_.hardware_parameters.at(key));
  }
  uint32_t drive_product(const std::string &name) const {
    const auto key = name + "_product_code";
    return integer(info_.hardware_parameters.count(key) ? key : "product_code");
  }
  static bool matches_interfaces(const auto &expected, const auto &declared) {
    return expected.size() == declared.size() &&
           std::all_of(
               expected.begin(), expected.end(), [&](const auto &iface) {
                 return std::any_of(
                     declared.begin(), declared.end(), [&](const auto &item) {
                       return item.name == iface.get_interface_name();
                     });
               });
  }

  bool add_plate_inputs() {
    const auto add = [&](const char *key) -> const FieldTerminal * {
      const auto position = integer(key);
      if (position > UINT16_MAX ||
          std::any_of(field_terminals_.begin(), field_terminals_.end(),
                      [position](const auto &terminal) {
                        return terminal.position == position;
                      }))
        throw std::invalid_argument(key);
      return &field_terminals_.emplace_back("ed3078_" + std::to_string(position),
                                           position, FieldTerminalType::Ed3078);
    };
    try {
      // Reserve before taking addresses into the vector. No more terminals
      // are added after the force-plate inputs.
      field_terminals_.reserve(field_terminals_.size() + 2);
      primary_plate_input_ = add("force_plate_ed3078_position");
      if (info_.hardware_parameters.count("right_force_plate_ed3078_position"))
        secondary_plate_input_ = add("right_force_plate_ed3078_position");
      if (!secondary_plate_input_ && elm_name_.empty())
        throw std::invalid_argument(
            "The right force plate requires an ELM3604 or a second ED3078");
      return true;
    } catch (const std::exception &error) {
      RCLCPP_ERROR(rclcpp::get_logger("riser_system"),
                   "Force-plate input configuration: %s", error.what());
      return false;
    }
  }

  void read_force_plates() {
    const auto &primary = primary_plate_input_->channels;
    left_plate_.read({primary[0].value, primary[1].value, primary[2].value,
                      primary[3].value, primary[4].value, primary[5].value});
    // Both terminals use the same Fz, Mx, My, Mz order on channels 1 to 4.
    auto right_tail = elm_.volts;
    if (secondary_plate_input_)
      for (size_t i = 0; i < right_tail.size(); ++i)
        right_tail[i] = secondary_plate_input_->channels[i].value;
    right_plate_.read({primary[6].value, primary[7].value, right_tail[0],
                       right_tail[1], right_tail[2], right_tail[3]});
  }

  bool add_field_terminal(const hardware_interface::ComponentInfo &resource,
                          FieldTerminalType type) {
    try {
      const auto position = parse_integer(resource.name.substr(7));
      if (position > UINT16_MAX ||
          std::any_of(field_terminals_.begin(), field_terminals_.end(),
                      [&](const auto &terminal) {
                        return terminal.position == position;
                      }))
        return false;
      auto &terminal =
          field_terminals_.emplace_back(resource.name, position, type);
      std::vector<hardware_interface::StateInterface> states;
      std::vector<hardware_interface::CommandInterface> commands;
      terminal.export_states(states);
      terminal.export_commands(commands);
      return matches_interfaces(states, resource.state_interfaces) &&
             matches_interfaces(commands, resource.command_interfaces);
    } catch (const std::exception &error) {
      RCLCPP_ERROR(rclcpp::get_logger("riser_system"), "%s: %s",
                   resource.name.c_str(), error.what());
      return false;
    }
  }
  std::vector<G5Identity> check_topology() {
    ec_master_info_t bus{};
    if (ecrt_master(master_, &bus))
      throw std::runtime_error("Cannot read EtherCAT master inventory");
    if (bus.scan_busy || !bus.link_up)
      throw std::runtime_error("EtherCAT topology unavailable: link " +
                               std::string(bus.link_up ? "up" : "down") +
                               ", slaves " + std::to_string(bus.slave_count) +
                               ", scan busy " + std::to_string(bus.scan_busy));
    std::vector<G5Identity> detected;
    std::set<uint32_t> peripherals;
    int coupler = -1;
    for (unsigned i = 0; i < bus.slave_count; ++i) {
      ec_slave_info_t found{};
      if (ecrt_master_get_slave(master_, i, &found))
        throw std::runtime_error("Cannot read slave identity at " +
                                 std::to_string(i));
      if (found.vendor_id == Elm3604::vendor) {
        if (found.product_code == Elm3604::coupler && coupler < 0)
          coupler = i;
        if (coupler >= 0)
          peripherals.insert(i);
      } else if (coupler >= 0) {
        throw std::runtime_error(
            "Unexpected slave downstream of the EK1100 at " +
            std::to_string(i));
      }
      detected.push_back({found.vendor_id, found.product_code,
                          found.revision_number, found.alias,
                          found.serial_number});
    }
    std::vector<AxisAddress> addresses;
    for (const std::string name :
         {"bottom_motor", "top_motor", "torso_motor", "hip_motor"}) {
      if (!info_.hardware_parameters.count(name + "_position"))
        continue;
      const bool enabled =
          std::any_of(axes_.begin(), axes_.end(),
                      [&](const auto &a) { return a.name == name; });
      addresses.push_back({name, integer(name + "_position"),
                           integer(name + "_alias"), integer(name + "_serial"),
                           enabled, drive_product(name)});
    }
    validate_topology(addresses, detected, peripherals);
    // Unselected Beckhoff terminals remain outside the process image.
    if (!elm_name_.empty() &&
        (!peripherals.count(elm_position_) ||
         detected[elm_position_].product != Elm3604::product ||
         detected[elm_position_].revision != Elm3604::revision ||
         (elm_.domain && coupler != coupler_position_)))
      throw std::runtime_error(
          "Expected the ELM3604-0002 downstream of the EK1100 at ring position " +
          std::to_string(elm_position_));
    for (const auto &input : digital_)
      if (!peripherals.count(input.position) ||
          detected[input.position].product != El1124::product)
        throw std::runtime_error("Expected EL1124 at ring position " +
                                 std::to_string(input.position));
    for (const auto &terminal : field_terminals_)
      if (!peripherals.count(terminal.position) ||
          detected[terminal.position].product != terminal.product)
        throw std::runtime_error("EtherCAT terminal identity mismatch: " +
                                 terminal.name);
    coupler_position_ = coupler;
    for (size_t i = 0; i < info_.sensors.size(); ++i) {
      const auto &sensor = info_.sensors[i].name;
      if (!is_excluded(sensor))
        continue;
      const auto name = sensor.substr(0, sensor.size() - 9) + "_motor";
      const auto found =
          std::find_if(addresses.begin(), addresses.end(),
                       [&](const auto &a) { return a.name == name; });
      excluded_discovered_[i] = found != addresses.end() &&
                                found->ring < detected.size() &&
                                !peripherals.count(found->ring);
    }
    return detected;
  }
  static bool is_excluded(const std::string &name) {
    return name.size() > 9 && name.ends_with("_excluded");
  }

  void release() {
    if (master_)
      ecrt_release_master(master_);
    {
      std::lock_guard lock(capture_mutex_);
      profile_.stop();
      capture_directory_.clear();
    }
    telemetry_.reset();
    plot_due_ = false;
    master_ = nullptr;
    send_sequence_ = 0;
    domain_ = nullptr;
    epoch_ = {};
    elm_ = {};
    left_plate_.clear();
    right_plate_.clear();
    for (auto &input : digital_) {
      input.domain = nullptr;
      input.slave = nullptr;
      input.data = nullptr;
      input.clear();
    }
    for (auto &terminal : field_terminals_) {
      terminal.domain = nullptr;
      terminal.slave = nullptr;
      terminal.data = nullptr;
      terminal.reset();
    }
    for (auto &pitch : pitch_joints_) {
      pitch.transmission = {};
      pitch.valid = false;
      pitch.claim = 0;
    }
    read_time_s_ = read_time_monotonic_s_ = NAN;
    lateral_claim_ = 0;
    ml_valid_ = false;
    ml_.valid = 0.;
    for (auto &a : axes_) {
      a.discovered = 0;
      a.feedback_valid = 0;
      a.ready_ = 0;
      a.position_counts = a.velocity_counts_s = NAN;
      a.record_sent(nullptr, false);
    }
    std::fill(excluded_discovered_.begin(), excluded_discovered_.end(), NAN);
    data_ = nullptr;
  }

  static uint64_t clock_ns(Clock::time_point time) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               time.time_since_epoch())
        .count();
  }

  static double offset_ns(Clock::time_point time, Clock::time_point origin) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(time - origin)
        .count();
  }

  int send(bool stopping, Clock::time_point deadline = {},
           bool profiling = false) {
    if (!stopping && (lateral_claim_.load() & MlCommand))
      ml_.stage(std::min(ml_.axes[0]->speed_limit, ml_.axes[1]->speed_limit));
    for (auto &pitch : pitch_joints_) {
      const unsigned mode = pitch.claim;
      if (!stopping && mode > Linear)
        pitch.drive->command_ = pitch.transmission.carriage_command(
            mode == PitchPosition, pitch.drive->position_,
            pitch.drive->speed_limit);
    }
    for (auto &a : axes_) {
      a.stage(data_, commissioning_disabled_, stopping, a.speed_limit,
              a.velocity_scale);
    }
    for (auto &terminal : field_terminals_)
      terminal.stage(!commissioning_disabled_ && !stopping);
    auto now = Clock::now();
    const bool prepared_late = now > deadline;
    while (now < deadline)
      now = Clock::now();

    const int reference =
        ecrt_master_sync_reference_clock_to(master_, clock_ns(now));
    const int slaves = ecrt_master_sync_slave_clocks(master_);
    // Allow 5% of a period for dispatch after the spin, including DC queueing.
    const auto dispatch_margin = std::chrono::nanoseconds(cycle_ns_ / 20);
    const bool late =
        deadline != Clock::time_point{} &&
        (prepared_late || Clock::now() - deadline > dispatch_margin);
    if (late || reference || slaves) {
      for (auto &a : axes_) {
        a.guard_.trip(late ? 2 : 1);
        a.stage(data_, commissioning_disabled_, true, a.speed_limit,
                a.velocity_scale);
      }
      for (auto &terminal : field_terminals_)
        terminal.stage(false);
    }
    const int queued = ecrt_domain_queue(domain_);
    const int elm_queued = elm_.domain ? ecrt_domain_queue(elm_.domain) : 0;
    for (auto &input : digital_)
      input.queue();
    for (auto &terminal : field_terminals_)
      if (ecrt_domain_queue(terminal.domain))
        terminal.lost_frame();
    if (elm_queued)
      elm_.clear();

    if (profiling)
      send_call_offset_ns_ = offset_ns(Clock::now(), last_);
    const int sent = ecrt_master_send(master_);
    if (sent) {
      for (auto &terminal : field_terminals_)
        terminal.lost_frame();
      elm_.clear();
    }
    if (force_plates_) {
      if (!primary_plate_input_->pdo_valid) {
        left_plate_.clear();
        right_plate_.clear();
      } else if (secondary_plate_input_ ? !secondary_plate_input_->pdo_valid
                                        : elm_queued != 0) {
        right_plate_.clear();
      }
    }
    ++send_sequence_;
    if (profiling) {
      staged_sequence_ = send_sequence_;
      ref_sync_offset_ns_ = reference ? NAN : offset_ns(now, last_);
    }
    for (auto &a : axes_) {
      if (queued || sent)
        a.guard_.trip();
      a.record_sent(data_, !queued && !sent);
    }
    return (!!reference) | ((!!slaves) << 1) | ((!!queued) << 2) |
           ((!!elm_queued) << 3) | ((!!sent) << 4) | (late ? kLateWrite : 0);
  }

  void start_capture() {
    auto bindings = state_bindings<StateBinding>();
    for (const auto &terminal : field_terminals_)
      terminal.bind_capture(bindings);
    const auto command = CapturePhase::Command;
    const auto sent = CapturePhase::Send;
    dc_profile_.bind(bindings);
    bindings.emplace_back("ethercat", "receive_send_sequence",
                          &receive_sequence_);
    bindings.emplace_back("ethercat", "staged_send_sequence", &staged_sequence_,
                          sent);
    bindings.emplace_back("ethercat", "application_time_from_read_ns",
                          &app_time_offset_ns_);
    bindings.emplace_back("ethercat", "reference_target_from_read_ns",
                          &ref_sync_offset_ns_, sent);
    bindings.emplace_back("ethercat", "send_call_from_read_ns",
                          &send_call_offset_ns_, sent);
    bindings.emplace_back("controller_timing", "available",
                          &controller_timing_available_);
    bindings.emplace_back("controller_timing", "unlisted_updates",
                          &controller_timing_.unlisted_updates, command);
    for (const auto &entry : controller_timing_.entries)
      bindings.emplace_back("controller_update_ns", entry.name,
                            &entry.update_ns, command);
    bindings.emplace_back("ethercat", "motor_wkc", &motor_wkc_);
    bindings.emplace_back("ethercat", "motor_wc_state", &motor_wc_state_);
    bindings.emplace_back("ethercat", "read_error_mask", &read_errors_);
    bindings.emplace_back("ethercat", "shutdown_requested",
                          &recording_shutdown_, sent);
    for (size_t i = 0; i < axes_.size(); ++i) {
      const auto &axis = axes_[i];
      const auto &drive = drive_capture_[i];
      bindings.emplace_back(axis.name, "al_state", &slave_al_state_[i]);
      bindings.emplace_back(axis.name, "command_velocity_m_s", &axis.command_,
                            command);
      bindings.emplace_back(axis.name, "command_calibration_midpoint_m",
                            &axis.calibration_midpoint, command);
      bindings.emplace_back(axis.name, "command_calibration_half_travel_m",
                            &axis.calibration_half_travel, command);
      bindings.emplace_back(axis.name, "velocity_claimed",
                            &drive.velocity_claimed, sent);
      bindings.emplace_back(axis.name, "calibrating", &drive.calibrating, sent);
      bindings.emplace_back(axis.name, "velocity_limit_blocked",
                            &drive.limit_blocked, sent);
      bindings.emplace_back(axis.name, "pdo_target_velocity_counts_s",
                            &drive.target_velocity, sent);
      bindings.emplace_back(axis.name, "pdo_controlword", &drive.controlword,
                            sent);
      bindings.emplace_back(axis.name, "pdo_mode", &drive.mode, sent);
      bindings.emplace_back(axis.name, "pdo_torque_offset_raw",
                            &drive.torque_offset, sent);
    }
    for (auto &pitch : pitch_joints_) {
      if (!pitch.declared)
        continue;
      if (pitch.position_command)
        bindings.emplace_back(pitch.name, "command_position_rad",
                              &pitch.transmission.position_command, command);
      if (pitch.velocity_command)
        bindings.emplace_back(pitch.name, "command_velocity_rad_s",
                              &pitch.transmission.velocity_command, command);
      bindings.emplace_back(pitch.name, "command_mode_mask",
                            &pitch.captured_claim, sent);
    }
    if (has_ml_) {
      bindings.emplace_back(kMl, "command_velocity_rad_s", &ml_.command,
                            command);
      bindings.emplace_back(kMl, "command_mode_mask", &ml_claim_, sent);
    }
    if (elm_.domain) {
      bindings.emplace_back("ethercat", "elm_wkc", &elm_.wkc);
      bindings.emplace_back("ethercat", "elm_wc_state", &elm_.wc_state);
      bindings.emplace_back("ethercat", "elm_operational", &elm_.operational);
      bindings.emplace_back("elm", "channel_1_6005_ns_lo", &elm_.timestamp.lo);
      bindings.emplace_back("elm", "channel_1_6005_ns_hi", &elm_.timestamp.hi);
      for (size_t i = 0; i < elm_.headers.size(); ++i) {
        const auto channel = "channel_" + std::to_string(i + 1);
        bindings.emplace_back("elm", channel + "_status", &elm_.headers[i]);
        bindings.emplace_back("elm", channel + "_raw_counts",
                              &elm_.raw_counts[i]);
        bindings.emplace_back("elm", channel + "_counter_delta",
                              &elm_.counter_delta[i]);
      }
    }
    if (!wrench_capture_.empty()) {
      const auto &fields = wrench_gpio_->command_interfaces;
      for (size_t i = 0; i < fields.size(); ++i)
        bindings.emplace_back("ankle_wrench", fields[i].name,
                              &wrench_capture_[i], sent);
    }
    capture_path_ = profile_.start(capture_directory_, std::move(bindings),
                                   cycle_ns_, commissioning_disabled_);
  }

  void setup_telemetry() {
    const auto optional_integer = [this](const char *key, uint32_t fallback) {
      return info_.hardware_parameters.count(key) ? integer(key) : fallback;
    };
    const auto servo_decimation = optional_integer("servo_plot_decimation", 0);
    const auto wrench_decimation =
        optional_integer("wrench_plot_decimation", 0);
    if (!servo_decimation && !wrench_decimation)
      return;
    const auto cpu = optional_integer("plot_cpu", CPU_SETSIZE);
    if (cpu > CPU_SETSIZE || (wrench_decimation && wrench_capture_.empty()))
      throw std::invalid_argument(
          "Invalid plot CPU or missing wrench interfaces");
    auto node = get_node();
    if (!node)
      throw std::runtime_error(
          "A hardware node is required for plot telemetry");

    std::vector<StateBinding> wrench;
    if (wrench_decimation) {
      const auto &fields = wrench_gpio_->command_interfaces;
      for (size_t i = 0; i < fields.size() - 1; ++i)
        wrench.emplace_back("ankle_wrench", fields[i].name,
                            &wrench_capture_[i]);
    }
    telemetry_.configure(*node, servo_decimation, wrench_decimation,
                         cpu == CPU_SETSIZE ? -1 : static_cast<int>(cpu),
                         state_bindings<StateBinding>(), wrench);
  }

  void setup_capture() {
    const auto path = info_.hardware_parameters.find("profile_dir");
    if (path == info_.hardware_parameters.end() || path->second.empty())
      return;
    std::lock_guard lock(capture_mutex_);
    capture_directory_ = path->second;
    if (auto node = get_node(); node && !capture_start_) {
      capture_start_ = node->create_service<Trigger>(
          "/riser/start_capture",
          [this](const Trigger::Request::SharedPtr,
                 Trigger::Response::SharedPtr response) {
            std::lock_guard lock(capture_mutex_);
            if (capture_directory_.empty() || !active_ || shutdown_requested_) {
              response->message =
                  "Full-rate capture needs active EtherCAT hardware";
              return;
            }
            if (profile_.running()) {
              response->message =
                  "Full-rate capture already recording: " + capture_path_;
              return;
            }
            try {
              start_capture();
              response->success = true;
              response->message = capture_path_;
            } catch (const std::exception &error) {
              response->message = error.what();
            }
          });
      capture_stop_ = node->create_service<Trigger>(
          "/riser/stop_capture", [this](const Trigger::Request::SharedPtr,
                                        Trigger::Response::SharedPtr response) {
            std::lock_guard lock(capture_mutex_);
            if (!profile_.running()) {
              response->message = "Full-rate capture is idle";
              return;
            }
            const auto path = profile_.stop();
            response->success = !path.empty();
            response->message =
                path.empty() ? "MCAP writer failed; inspect the launch log"
                             : path;
          });
      capture_status_ = node->create_service<Trigger>(
          "/riser/capture_status",
          [this](const Trigger::Request::SharedPtr,
                 Trigger::Response::SharedPtr response) {
            std::lock_guard lock(capture_mutex_);
            response->success = profile_.running();
            response->message =
                response->success ? capture_path_ : "Full-rate capture is idle";
          });
    }
    const auto autostart = info_.hardware_parameters.find("capture_on_start");
    if (autostart == info_.hardware_parameters.end() ||
        autostart->second == "true")
      start_capture();
  }

  void record_outputs(bool stopping) {
    recording_shutdown_ = stopping;
    const auto lateral = lateral_claim_.load();
    for (auto &pitch : pitch_joints_)
      pitch.captured_claim = pitch.claim.load();
    ml_claim_ = lateral;
    for (size_t i = 0; i < axes_.size(); ++i) {
      const auto &axis = axes_[i];
      auto &drive = drive_capture_[i];
      const bool mapped_pitch = std::any_of(
          std::begin(pitch_joints_), std::end(pitch_joints_),
          [&](const auto &pitch) {
            return pitch.drive == &axis && pitch.claim.load() > Linear;
          });
      const bool mapped =
          mapped_pitch ||
          ((axis.name == "hip_motor" || axis.name == "torso_motor") &&
           (lateral & MlCommand));
      drive.velocity_claimed = axis.claimed_ && !mapped;
      drive.calibrating = axis.calibrating;
      drive.limit_blocked = axis.limit_blocked;
      drive.controlword = pdo::read_u16(data_ + axis.cw_);
      drive.target_velocity = pdo::read_s32(data_ + axis.target_);
      drive.mode = EC_READ_S8(data_ + axis.mode_);
      drive.torque_offset = pdo::read_s16(data_ + axis.torque_offset_cmd_);
    }
    if (!wrench_capture_.empty() && wrench_capture_.back() != 1.)
      std::fill(wrench_capture_.begin(), wrench_capture_.end() - 1, NAN);
  }

public:
  ~RiserSystem() override { release(); }
  hardware_interface::CallbackReturn
  on_init(const hardware_interface::HardwareComponentInterfaceParams &params)
      override {
    const auto &info = params.hardware_info;
    if (SystemInterface::on_init(params) !=
            hardware_interface::CallbackReturn::SUCCESS ||
        info.joints.empty() || info.joints.size() > 7)
      return hardware_interface::CallbackReturn::ERROR;
    excluded_discovered_.assign(info.sensors.size(), NAN);
    const auto has_state = [](const auto &sensor, const char *name) {
      return std::any_of(
          sensor.state_interfaces.begin(), sensor.state_interfaces.end(),
          [name](const auto &state) { return state.name == name; });
    };
    bool button_alias = false, left_declared = false, right_declared = false;
    for (const auto &sensor : info.sensors) {
      if (sensor.name.starts_with("elm3604_")) {
        if (!elm_name_.empty() || !sensor.command_interfaces.empty())
          return hardware_interface::CallbackReturn::ERROR;
        try {
          elm_position_ = parse_integer(sensor.name.substr(8));
        } catch (const std::exception &) {
          return hardware_interface::CallbackReturn::ERROR;
        }
        std::vector<hardware_interface::StateInterface> states;
        elm_.export_states(sensor.name, states);
        if (elm_position_ > UINT16_MAX ||
            !matches_interfaces(states, sensor.state_interfaces))
          return hardware_interface::CallbackReturn::ERROR;
        elm_name_ = sensor.name;
        continue;
      }
      const bool buttons = sensor.name == El1124::button_alias;
      if (buttons || sensor.name.starts_with("el1124_")) {
        const auto &channels = buttons ? El1124::buttons : El1124::channels;
        if (!sensor.command_interfaces.empty() ||
            sensor.state_interfaces.size() != channels.size() + !buttons ||
            !std::all_of(channels.begin(), channels.end(),
                         [&](const auto *channel) {
                           return has_state(sensor, channel);
                         }))
          return hardware_interface::CallbackReturn::ERROR;
        if (buttons) {
          if (button_alias)
            return hardware_interface::CallbackReturn::ERROR;
          button_alias = true;
        } else {
          try {
            const auto position = parse_integer(sensor.name.substr(7));
            if (position > UINT16_MAX || !has_state(sensor, "pdo_valid") ||
                std::any_of(digital_.begin(), digital_.end(),
                            [&](const auto &input) {
                              return input.position == position;
                            }))
              return hardware_interface::CallbackReturn::ERROR;
            digital_.push_back({sensor.name, position});
          } catch (const std::exception &) {
            return hardware_interface::CallbackReturn::ERROR;
          }
        }
        continue;
      }
      if (sensor.name == left_plate_.name || sensor.name == right_plate_.name) {
        const bool left = sensor.name == left_plate_.name;
        auto &declared = left ? left_declared : right_declared;
        auto &plate = left ? left_plate_ : right_plate_;
        std::vector<hardware_interface::StateInterface> states;
        plate.export_states(states);
        if (declared || !sensor.command_interfaces.empty() ||
            !matches_interfaces(states, sensor.state_interfaces))
          return hardware_interface::CallbackReturn::ERROR;
        declared = true;
        continue;
      }
      if (!is_excluded(sensor.name) || sensor.state_interfaces.size() != 1 ||
          sensor.state_interfaces[0].name != "discovered")
        return hardware_interface::CallbackReturn::ERROR;
    }
    if (button_alias) {
      try {
        const auto position = integer("button_el1124_position");
        const auto input = std::find_if(digital_.begin(), digital_.end(),
                                        [&](const auto &terminal) {
                                          return terminal.position == position;
                                        });
        if (input == digital_.end())
          return hardware_interface::CallbackReturn::ERROR;
        button_terminal_ = &*input;
      } catch (const std::exception &) {
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
    for (const auto &gpio : info_.gpios) {
      if (gpio.name.starts_with("ed4072_") ||
          gpio.name.starts_with("el2124_")) {
        const auto type = gpio.name.starts_with("ed4072_")
                              ? FieldTerminalType::Ed4072
                              : FieldTerminalType::El2124;
        if (!add_field_terminal(gpio, type))
          return hardware_interface::CallbackReturn::ERROR;
        continue;
      }
      if (wrench_gpio_ || gpio.name != "ankle_wrench_capture")
        return hardware_interface::CallbackReturn::ERROR;
      const auto &fields = gpio.command_interfaces;
      if (fields.empty() || fields.back().name != "updated")
        return hardware_interface::CallbackReturn::ERROR;
      wrench_gpio_ = &gpio;
      wrench_capture_.assign(fields.size(), NAN);
    }
    force_plates_ = left_declared && right_declared;
    if (left_declared != right_declared ||
        (force_plates_ && !add_plate_inputs()))
      return hardware_interface::CallbackReturn::ERROR;
    std::set<std::string> joint_names;
    const std::set<std::string> supported{"bottom_motor", "top_motor",
                                          "torso_motor", "hip_motor"};
    for (const auto &j : info.joints) {
      if (!joint_names.insert(j.name).second)
        return hardware_interface::CallbackReturn::ERROR;
      const auto pitch =
          std::find_if(std::begin(pitch_joints_), std::end(pitch_joints_),
                       [&](const auto &axis) { return j.name == axis.name; });
      if (pitch != std::end(pitch_joints_)) {
        pitch->declared = true;
        for (const auto &interface : j.command_interfaces) {
          if (interface.name == "position")
            pitch->position_command = true;
          else if (interface.name == "velocity")
            pitch->velocity_command = true;
          else
            return hardware_interface::CallbackReturn::ERROR;
        }
        continue;
      }
      if (j.name == kMl) {
        if (j.command_interfaces.size() != 1 ||
            j.command_interfaces.front().name != "velocity")
          return hardware_interface::CallbackReturn::ERROR;
        has_ml_ = true;
        continue;
      }
      if (!supported.count(j.name))
        return hardware_interface::CallbackReturn::ERROR;
      auto &a = axes_.emplace_back();
      a.name = j.name;
      a.key = a.name + "/velocity";
      a.midpoint_key = a.name + "/calibration_midpoint";
      for (size_t i = 0; i < a.pdo_commands.size(); ++i)
        a.pdo_command_keys[i] = a.name + "/" + a.pdo_commands[i];
      std::vector<hardware_interface::StateInterface> expected_states;
      std::vector<hardware_interface::CommandInterface> expected_commands;
      a.export_states(expected_states);
      a.export_commands(expected_commands);
      if (!matches_interfaces(expected_states, j.state_interfaces) ||
          !matches_interfaces(expected_commands, j.command_interfaces))
        return hardware_interface::CallbackReturn::ERROR;
    }
    if (has_ml_) {
      for (auto &a : axes_) {
        if (a.name == "torso_motor")
          ml_.axes[0] = &a;
        if (a.name == "hip_motor")
          ml_.axes[1] = &a;
      }
      if (!ml_.axes[0] || !ml_.axes[1])
        return hardware_interface::CallbackReturn::ERROR;
    }
    for (auto &pitch : pitch_joints_) {
      if (!pitch.declared)
        continue;
      const auto drive =
          std::find_if(axes_.begin(), axes_.end(),
                       [&](const auto &a) { return a.name == pitch.motor; });
      if (drive == axes_.end())
        return hardware_interface::CallbackReturn::ERROR;
      pitch.drive = &*drive;
    }
    if (axes_.empty())
      return hardware_interface::CallbackReturn::ERROR;
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  template <class Binding> std::vector<Binding> state_bindings() {
    std::vector<Binding> result;
    for (auto &a : axes_)
      a.export_states(result);
    if (has_ml_) {
      result.emplace_back(kMl, "position", &ml_.position);
      result.emplace_back(kMl, "velocity", &ml_.velocity);
      result.emplace_back(kMl, "valid", &ml_.valid);
      result.emplace_back(kMl, "separation_limit", &ml_.separation_limit);
      result.emplace_back(kMl, "reverse_limit", &ml_.reverse);
      result.emplace_back(kMl, "forward_limit", &ml_.forward);
    }
    for (auto &pitch : pitch_joints_) {
      if (!pitch.declared)
        continue;
      auto &transmission = pitch.transmission;
      result.emplace_back(pitch.name, "position", &transmission.position);
      result.emplace_back(pitch.name, "velocity", &transmission.velocity);
      result.emplace_back(pitch.name, "valid", &transmission.valid);
      result.emplace_back(pitch.name, "reverse_limit",
                          &transmission.reverse_limit);
      result.emplace_back(pitch.name, "forward_limit",
                          &transmission.forward_limit);
    }
    if (!wrench_capture_.empty())
      result.emplace_back(wrench_gpio_->name, "active",
                          &wrench_capture_active_);
    if (force_plates_) {
      left_plate_.export_states(result);
      right_plate_.export_states(result);
      result.emplace_back(info_.name, "read_time", &read_time_s_);
      result.emplace_back(info_.name, "read_time_monotonic",
                          &read_time_monotonic_s_);
    }
    if (!elm_name_.empty())
      elm_.export_states(elm_name_, result);
    for (auto &input : digital_) {
      for (std::size_t i = 0; i < El1124::channels.size(); ++i)
        result.emplace_back(input.name, El1124::channels[i], &input.values[i]);
      result.emplace_back(input.name, "pdo_valid", &input.pdo_valid);
    }
    for (auto &terminal : field_terminals_)
      terminal.export_states(result);
    if (button_terminal_)
      for (std::size_t i = 0; i < El1124::buttons.size(); ++i)
        result.emplace_back(El1124::button_alias, El1124::buttons[i],
                            &button_terminal_->values[i]);
    for (size_t i = 0; i < info_.sensors.size(); ++i)
      if (is_excluded(info_.sensors[i].name))
        result.emplace_back(info_.sensors[i].name, "discovered",
                            &excluded_discovered_[i]);
    return result;
  }
  std::vector<hardware_interface::StateInterface>
  export_state_interfaces() override {
    return state_bindings<hardware_interface::StateInterface>();
  }
  std::vector<hardware_interface::CommandInterface>
  export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> result;
    for (auto &a : axes_)
      a.export_commands(result);
    for (size_t i = 0; i < wrench_capture_.size(); ++i) {
      const auto &gpio = *wrench_gpio_;
      result.emplace_back(gpio.name, gpio.command_interfaces[i].name,
                          &wrench_capture_[i]);
    }
    for (auto &terminal : field_terminals_)
      terminal.export_commands(result);
    if (has_ml_)
      result.emplace_back(kMl, "velocity", &ml_.command);
    for (auto &pitch : pitch_joints_) {
      if (pitch.position_command)
        result.emplace_back(pitch.name, "position",
                            &pitch.transmission.position_command);
      if (pitch.velocity_command)
        result.emplace_back(pitch.name, "velocity",
                            &pitch.transmission.velocity_command);
    }
    return result;
  }
  hardware_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &) override {
    release();
    shutdown_requested_ = shutdown_confirmed_ = false;
    try {
      position_scale_ = number("position_units_per_m");
      velocity_scale_ = number("velocity_units_per_m_s");
      speed_limit_ = number("max_velocity_m_s");
      cycle_ns_ = integer("cycle_ns");
      const auto shift = info_.hardware_parameters.count("sync0_shift_ns")
                             ? integer("sync0_shift_ns")
                             : 0;
      const auto elm_shift =
          info_.hardware_parameters.count("elm_sync0_shift_ns")
              ? integer("elm_sync0_shift_ns")
              : 0;
      const auto disabled =
          info_.hardware_parameters.count("commissioning_disabled")
              ? integer("commissioning_disabled")
              : 1;
      if (!valid_scale(position_scale_) || !valid_scale(velocity_scale_) ||
          !valid_scale(speed_limit_) || cycle_ns_ < 250000 ||
          cycle_ns_ > 4000000 || shift >= cycle_ns_ || elm_shift >= cycle_ns_ ||
          disabled > 1 ||
          !safe_velocity(speed_limit_, speed_limit_, velocity_scale_))
        throw std::invalid_argument("identity, scaling, timing or limits");
      commissioning_disabled_ = disabled != 0;
      if (force_plates_)
        for (auto *plate : {&left_plate_, &right_plate_}) {
          const auto key = plate->name + "_calibration";
          if (!plate->configure(info_.hardware_parameters.at(key)))
            throw std::invalid_argument("Invalid " + key);
        }
      for (auto &pitch : pitch_joints_) {
        if (!pitch.declared)
          continue;
        const auto &prefix = pitch.prefix;
        const bool backboard = pitch.geometry == riser_kinematics::FramePitch;
        if (!pitch.transmission.configure(
                pitch.geometry,
                {number(prefix + "_lower_rad"), number(prefix + "_upper_rad")},
                number(prefix + "_rate_rad_s"),
                number(prefix + "_position_gain_s_inv"),
                backboard ? number("backboard_neutral_cad_rad") : 0.,
                pitch.angle_sign,
                backboard ? number("backboard_encoder_sign") : 1.))
          throw std::invalid_argument("Invalid pitch calibration: " +
                                      pitch.name);
      }
      if (has_ml_) {
        ml_.lower = number("ml_lower_rad");
        ml_.upper = number("ml_upper_rad");
        ml_.rate = number("ml_rate_rad_s");
        ml_.max_separation = number("ml_max_separation_m");
        if (ml_.mapping.configure(
                info_.hardware_parameters.at("ml_anthropometry"),
                {ml_.lower, ml_.upper}) != riser_kinematics::Error::None ||
            !valid_scale(ml_.rate) || !valid_scale(ml_.max_separation))
          throw std::invalid_argument("Invalid ML calibration settings");
      }
      master_ = ecrt_request_master(integer("master_index"));
      if (!master_)
        throw std::runtime_error("request master failed");
      const auto slaves = check_topology();
      // IgH 1.6 chooses its reference during the bus scan and does not
      // reliably apply a later ecrt_master_select_reference_clock request.
      const auto first_drive =
          std::find_if(slaves.begin(), slaves.end(), [](const auto &slave) {
            return slave.vendor == kOmronVendor &&
                   supported_g5_product(slave.product);
          });
      const auto reference_position =
          static_cast<uint32_t>(first_drive - slaves.begin());
      if (std::none_of(axes_.begin(), axes_.end(), [&](const auto &axis) {
            return integer(axis.name + "_position") == reference_position;
          }))
        throw std::runtime_error(
            "Include the first connected G5 at ring position " +
            std::to_string(reference_position) +
            " in enabled_axes to keep the IgH distributed-clock reference "
            "configured");
      const bool capture = info_.hardware_parameters.count("profile_dir") &&
                           !info_.hardware_parameters.at("profile_dir").empty();
      if (capture) {
        const int result = dc_profile_.configure(master_, slaves);
        if (result)
          RCLCPP_WARN(rclcpp::get_logger("riser_system"),
                      "Cyclic DC register capture unavailable (%d)", result);
        controller_timing_available_ = ControllerTiming::available();
        if (!controller_timing_available_)
          RCLCPP_WARN(rclcpp::get_logger("riser_system"),
                      "Controller update timing hook unavailable");
        controller_timing_.entries.clear();
        const auto names =
            info_.hardware_parameters.find("profile_controllers");
        if (names != info_.hardware_parameters.end()) {
          std::istringstream input(names->second);
          for (std::string name; input >> name;)
            controller_timing_.entries.push_back({std::move(name), 0.});
        }
      }
      domain_ = ecrt_master_create_domain(master_);
      if (!domain_)
        throw std::runtime_error("Cannot create PDO domain");
      for (auto &a : axes_) {
        const auto ring = integer(a.name + "_position");
        const auto torque_key = a.name + "_rated_torque_nm";
        a.rated_torque = info_.hardware_parameters.count(torque_key)
                             ? number(torque_key)
                             : NAN;
        const auto speed_key = a.name + "_max_velocity_m_s";
        a.speed_limit = info_.hardware_parameters.count(speed_key)
                            ? number(speed_key)
                            : speed_limit_;
        const auto scale_key = a.name + "_units_per_m";
        a.position_scale = position_scale_;
        a.velocity_scale = velocity_scale_;
        a.torque_angle_rel.fwd_coeff_ =
            torque_coefficients(a.name + "_torque_angle_fwd_coef");
        a.torque_angle_rel.rev_coeff_ =
            torque_coefficients(a.name + "_torque_angle_rev_coef");
        if (info_.hardware_parameters.count(scale_key))
          a.position_scale = a.velocity_scale = number(scale_key);
        if (!valid_scale(a.position_scale) || !valid_scale(a.velocity_scale) ||
            !valid_scale(a.speed_limit) ||
            !safe_velocity(a.speed_limit, a.speed_limit, a.velocity_scale))
          throw std::invalid_argument("Invalid speed limit for " + a.name);
        if ((!commissioning_disabled_ || !std::isnan(a.rated_torque)) &&
            !valid_scale(a.rated_torque))
          throw std::runtime_error("Missing motor rating: " + a.name);
        if (commissioning_disabled_) {
          a.virtual_half_travel =
              number(a.name + "_calibration_switch_span_m") / 2.;
          if (!valid_scale(a.virtual_half_travel))
            throw std::invalid_argument("Invalid switch span for " + a.name);
        }
        a.discovered = 1;
        a.slave_ = ecrt_master_slave_config(master_, 0, ring, kOmronVendor,
                                            drive_product(a.name));
        if (!a.slave_)
          throw std::runtime_error("Slave configuration failed: " + a.name);
        a.configure_pdos(domain_, cycle_ns_, shift);
      }
      if (!elm_name_.empty() &&
          (cycle_ns_ != Elm3604::cycle_ns ||
           !ecrt_master_slave_config(master_, 0, coupler_position_,
                                     Elm3604::vendor, Elm3604::coupler) ||
           !elm_.configure(master_, elm_position_, elm_shift, capture)))
        throw std::runtime_error("Cannot configure the ELM3604 input domain");
      for (auto &input : digital_)
        input.configure(master_, Elm3604::vendor);
      for (auto &terminal : field_terminals_)
        terminal.configure(master_);
      if (ecrt_master_activate(master_) || !(data_ = ecrt_domain_data(domain_)))
        throw std::runtime_error("master activation failed");
      for (auto &input : digital_)
        if (!(input.data = ecrt_domain_data(input.domain)))
          throw std::runtime_error("Missing process data for " + input.name);
      for (auto &terminal : field_terminals_)
        if (!(terminal.data = ecrt_domain_data(terminal.domain)))
          throw std::runtime_error("Missing process data for " + terminal.name);
      if (elm_.domain && !(elm_.data = ecrt_domain_data(elm_.domain)))
        throw std::runtime_error("Missing ELM3604 process data");
      if (capture && elm_.domain &&
          (elm_.timestamp_lo < 0 || elm_.timestamp_hi < 0))
        RCLCPP_WARN(rclcpp::get_logger("riser_system"),
                    "ELM SM3 does not provide both 0x6005 timestamp words");
      setup_telemetry();
      setup_capture();
      if (auto node = get_node(); node && !shutdown_service_) {
        shutdown_service_ = node->create_service<std_srvs::srv::Trigger>(
            "/riser/prepare_shutdown",
            [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                   std_srvs::srv::Trigger::Response::SharedPtr response) {
              shutdown_requested_.store(true);
              response->success = shutdown_confirmed_.load();
              response->message = response->success
                                      ? "Fresh PDOs confirm operation disabled "
                                        "on every configured drive"
                                      : "Waiting for operation-disabled PDOs "
                                        "from every configured drive";
            });
      }
    } catch (const std::exception &e) {
      RCLCPP_ERROR(rclcpp::get_logger("riser_system"), "%s", e.what());
      release();
      return hardware_interface::CallbackReturn::ERROR;
    }
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  hardware_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &) override {
    if (!data_)
      return hardware_interface::CallbackReturn::ERROR;
    try {
      check_topology();
    } catch (const std::exception &e) {
      RCLCPP_ERROR(rclcpp::get_logger("riser_system"), "%s", e.what());
      return hardware_interface::CallbackReturn::ERROR;
    }
    for (auto &a : axes_) {
      a.command_ = NAN;
      a.ready_ = a.feedback_valid = 0;
      a.guard_.reset(axes_.size() - 1);
      a.stats_ = {};
      a.virtual_position = a.virtual_velocity = 0.;
      a.torque_direction_ = 0;
      a.calibrating = false;
      a.calibration_midpoint = NAN;
      a.calibration_half_travel = 0.;
      a.claimed_ = false;
      a.pdo_command_claimed.fill(false);
      a.servo_inhibited = false;
    }
    for (auto &terminal : field_terminals_)
      terminal.reset();
    lateral_claim_ = 0;
    ml_valid_ = false;
    ml_.valid = 0.;
    disabled_cycles_ = 0;
    shutdown_confirmed_ = false;
    send_deadline_ = Clock::time_point::min();
    last_ = Clock::now();
    active_ = true;
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  hardware_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &) override {
    controller_timing_.end_cycle();
    if (data_)
      send(true);
    shutdown_confirmed_ = false;
    elm_.clear();
    left_plate_.clear();
    right_plate_.clear();
    for (auto &input : digital_)
      input.clear();
    for (auto &terminal : field_terminals_)
      terminal.reset();
    for (auto &pitch : pitch_joints_) {
      pitch.invalidate();
      pitch.claim = 0;
    }
    read_time_s_ = read_time_monotonic_s_ = NAN;
    lateral_claim_ = 0;
    ml_valid_ = false;
    ml_.valid = 0.;
    for (auto &a : axes_) {
      if (commissioning_disabled_ && active_)
        a.summary();
      a.claimed_ = false;
      a.command_ = NAN;
      a.feedback_valid = a.ready_ = 0;
      a.position_counts = a.velocity_counts_s = NAN;
    }
    active_ = false;
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  hardware_interface::CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State &) override {
    release();
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  hardware_interface::CallbackReturn
  on_shutdown(const rclcpp_lifecycle::State &state) override {
    if (active_)
      on_deactivate(state);
    release();
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  hardware_interface::CallbackReturn
  on_error(const rclcpp_lifecycle::State &state) override {
    return on_shutdown(state);
  }
  hardware_interface::return_type
  prepare_command_mode_switch(const std::vector<std::string> &start,
                              const std::vector<std::string> &stop) override {
    if ((shutdown_requested_.load() && !start.empty()) ||
        !riser_kinematics::command_claim(start) ||
        !riser_kinematics::command_claim(stop))
      return hardware_interface::return_type::ERROR;
    for (const auto &pitch : pitch_joints_) {
      if (!pitch.declared)
        continue;
      const unsigned incoming = pitch.claims(start);
      const unsigned remaining = pitch.claim & ~pitch.claims(stop);
      if ((incoming & (incoming - 1)) || (incoming && remaining) ||
          (incoming > Linear && !pitch.valid.load()) ||
          (incoming == PitchPosition && !pitch.position_command) ||
          (incoming == PitchVelocity && !pitch.velocity_command))
        return hardware_interface::return_type::ERROR;
    }
    const unsigned lateral_start = lateral_commands(start);
    const unsigned lateral_next =
        (lateral_claim_.load() & ~lateral_commands(stop)) | lateral_start;
    if ((lateral_next & MlCommand) && (lateral_next & ~MlCommand))
      return hardware_interface::return_type::ERROR;
    if ((lateral_start & MlCommand) && (!has_ml_ || !ml_valid_.load()))
      return hardware_interface::return_type::ERROR;
    return hardware_interface::return_type::OK;
  }
  hardware_interface::return_type
  perform_command_mode_switch(const std::vector<std::string> &start,
                              const std::vector<std::string> &stop) override {
    auto result = prepare_command_mode_switch(start, stop);
    if (result != hardware_interface::return_type::OK)
      return result;
    for (const auto &pitch : pitch_joints_)
      if (pitch.declared && pitch.claims(start) > Linear &&
          !pitch.drive->ready_)
        return hardware_interface::return_type::ERROR;
    const unsigned lateral_start = lateral_commands(start);
    const unsigned lateral_stop = lateral_commands(stop);
    const unsigned lateral_next =
        (lateral_claim_.load() & ~lateral_stop) | lateral_start;
    if (has_ml_ && (lateral_stop & MlCommand))
      for (auto *axis : ml_.axes)
        axis->claimed_ = false;
    for (auto &a : axes_) {
      a.switch_pdo_claims(start, stop);
      const auto pitch =
          std::find_if(std::begin(pitch_joints_), std::end(pitch_joints_),
                       [&](const auto &joint) { return joint.drive == &a; });
      const auto &midpoint = a.midpoint_key;
      if (std::find(stop.begin(), stop.end(), midpoint) != stop.end())
        a.calibrating = false;
      if (std::find(start.begin(), start.end(), midpoint) != start.end()) {
        a.calibrating = true;
        a.calibration_midpoint = NAN;
        a.calibration_half_travel = 0;
        if (has_ml_ && (&a == ml_.axes[0] || &a == ml_.axes[1]))
          ml_valid_ = false;
        if (pitch != std::end(pitch_joints_))
          pitch->invalidate();
      }
      if (pitch != std::end(pitch_joints_)) {
        const auto incoming = pitch->claims(start);
        const auto outgoing = pitch->claims(stop);
        if (outgoing) {
          pitch->claim &= ~outgoing;
          a.claimed_ = pitch->claim != 0;
        }
        if (incoming) {
          pitch->transmission.position_command = pitch->transmission.position;
          pitch->transmission.velocity_command = 0.;
          pitch->claim = incoming;
          a.claimed_ = true;
          a.limit_blocked = false;
          a.command_ = incoming == Linear ? NAN : 0.;
        }
        continue;
      }
      if (std::find(stop.begin(), stop.end(), a.key) != stop.end())
        a.claimed_ = false;
      if (std::find(start.begin(), start.end(), a.key) != start.end()) {
        a.claimed_ = true;
        a.limit_blocked = false;
        a.command_ = NAN;
      }
    }
    if (lateral_start & MlCommand) {
      ml_.command = 0.;
      for (auto *axis : ml_.axes) {
        axis->claimed_ = true;
        axis->limit_blocked = false;
        axis->command_ = 0.;
      }
    }
    lateral_claim_ = lateral_next;
    for (auto &terminal : field_terminals_)
      terminal.switch_commands(start, stop);
    return result;
  }
  hardware_interface::return_type read(const rclcpp::Time &,
                                       const rclcpp::Duration &) override {
    if (!active_)
      return hardware_interface::return_type::OK;
    const auto now = Clock::now();
    if (epoch_ == Clock::time_point{})
      epoch_ = now;
    // Infer the nearest scheduled tick and skip any intervening periods.
    const auto cycle = std::chrono::nanoseconds(cycle_ns_);
    const auto tick = epoch_ + cycle * ((now - epoch_ + cycle / 2) / cycle);
    send_deadline_ = tick + cycle / 2;
    const int time_result =
        ecrt_master_application_time(master_, clock_ns(tick));
    const auto interval = now - last_;
    const double dt = std::chrono::duration<double>(interval).count();
    last_ = now;
    const int receive_result = ecrt_master_receive(master_);
    const bool profiling = profile_.running();
    plot_due_ = telemetry_.begin_cycle();
    const auto acquired = (force_plates_ || profiling || plot_due_)
                              ? acquisition_clock_.now()
                              : rclcpp::Time(0, 0, RCL_SYSTEM_TIME);
    const auto acquired_monotonic = profiling
                                        ? CycleProfile::Clock::now()
                                        : CycleProfile::Clock::time_point{};
    if (plot_due_)
      plot_stamp_ = acquired;
    // The synchronous wrench controller sets this marker only after a
    // complete update. A deactivated controller leaves no fresh snapshot.
    if (!wrench_capture_.empty()) {
      wrench_capture_active_ = (profiling || telemetry_.wrench_due()) ? 1. : 0.;
      wrench_capture_.back() = 0.;
    }
    const int process_result = ecrt_domain_process(domain_);
    ec_domain_state_t domain{};
    const int domain_result = ecrt_domain_state(domain_, &domain);
    for (auto &input : digital_)
      input.read(!receive_result);
    for (auto &terminal : field_terminals_)
      terminal.read(!receive_result && (terminal.has_outputs() || !time_result));
    if (elm_.domain)
      elm_.read(!time_result && !receive_result, profiling);
    if (force_plates_) {
      read_force_plates();
      if (left_plate_.valid && right_plate_.valid) {
        read_time_s_ = acquired.seconds();
        read_time_monotonic_s_ =
            std::chrono::duration<double>(now.time_since_epoch()).count();
      }
    }
    int slave_errors = 0;
    for (auto &a : axes_) {
      const double previous_position = a.position_;
      ec_slave_config_state_t slave{};
      const int slave_result = ecrt_slave_config_state(a.slave_, &slave);
      if (profiling) {
        slave_al_state_[&a - axes_.data()] =
            slave_result ? NAN : slave.al_state;
        slave_errors |= !!slave_result;
      }
      const bool io_ok = !time_result && !receive_result && !process_result &&
                         !domain_result && !slave_result;
      a.read(data_, io_ok, slave, domain, interval, dt, cycle_ns_,
             commissioning_disabled_, a.position_scale, a.velocity_scale,
             a.speed_limit);
      // A reset or wrap can change encoder coordinates with a complete WKC.
      // Allow for adjacent PDO timing plus a small margin in encoder counts.
      const double max_step =
          2 * a.speed_limit * std::max(dt, cycle_ns_ * 1e-9) +
          4 / a.position_scale;
      const bool discontinuous =
          std::isfinite(a.calibration_midpoint) &&
          std::abs(a.position_ - previous_position) > max_step;
      const bool healthy =
          a.feedback_valid && !a.guard_.fault() && !discontinuous;
      if (!healthy)
        a.calibration_midpoint = NAN;
      for (auto &pitch : pitch_joints_) {
        if (pitch.drive != &a)
          continue;
        if (a.calibrating)
          pitch.transmission.establish_reference(a.calibration_midpoint,
                                                 a.calibration_half_travel);
        pitch.transmission.read(healthy, a.position_, a.velocity_,
                                a.reverse_limit_, a.forward_limit_);
        pitch.valid = pitch.transmission.valid == 1.;
      }
    }
    if (has_ml_) {
      ml_.read();
      ml_valid_ = ml_.valid == 1.;
    }
    if (shutdown_requested_.load()) {
      // Confirm only after a stop has been staged and sent by write().
      const bool off =
          std::all_of(axes_.begin(), axes_.end(), [](const auto &a) {
            return a.feedback_valid &&
                   !(static_cast<uint16_t>(a.statusword) & 0x0004);
          });
      if (!off)
        disabled_cycles_ = 0;
      shutdown_confirmed_ = disabled_cycles_ >= kDisabledConfirmationCycles;
    }
    if (profiling) {
      dc_profile_.capture(master_, !receive_result);
      receive_sequence_ = !receive_result && send_sequence_
                              ? static_cast<double>(send_sequence_)
                              : NAN;
      app_time_offset_ns_ = time_result ? NAN : offset_ns(tick, now);
      controller_timing_.begin_cycle();
      motor_wkc_ = domain_result ? NAN : domain.working_counter;
      motor_wc_state_ =
          domain_result ? NAN : static_cast<double>(domain.wc_state);
      read_errors_ = (!!time_result) | ((!!receive_result) << 1) |
                     ((!!process_result) << 2) | ((!!domain_result) << 3) |
                     (slave_errors << 4);
      profile_.read(now, interval, acquired.nanoseconds(), acquired_monotonic);
    }
    return hardware_interface::return_type::OK;
  }
  hardware_interface::return_type write(const rclcpp::Time &,
                                        const rclcpp::Duration &) override {
    controller_timing_.end_cycle();
    if (!active_)
      return hardware_interface::return_type::OK;
    const bool profiling = profile_.running();
    const auto entry = profiling ? CycleProfile::Clock::now()
                                 : CycleProfile::Clock::time_point{};
    const bool stopping = shutdown_requested_.load();
    if (profiling)
      profile_.commands();
    const auto deadline =
        std::exchange(send_deadline_, Clock::time_point::min());
    const int errors = send(stopping, deadline, profiling);
    if (profiling) {
      record_outputs(stopping);
      profile_.write(entry, errors);
    }
    if (std::exchange(plot_due_, false))
      telemetry_.publish(plot_stamp_, !wrench_capture_.empty() &&
                                          wrench_capture_.back() == 1.);
    if (stopping) {
      if (errors & kMotorWriteErrors) {
        disabled_cycles_ = 0;
        shutdown_confirmed_ = false;
      } else if (disabled_cycles_ < kDisabledConfirmationCycles) {
        ++disabled_cycles_;
      }
    }
    return hardware_interface::return_type::OK;
  }
};
} // namespace riser_hardware
PLUGINLIB_EXPORT_CLASS(riser_hardware::RiserSystem,
                       hardware_interface::SystemInterface)
