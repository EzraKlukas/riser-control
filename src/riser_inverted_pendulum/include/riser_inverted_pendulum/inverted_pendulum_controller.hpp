#pragma once

#include "inverted_pendulum_logic.hpp"
#include <array>
#include <atomic>
#include <controller_interface/controller_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>

namespace riser_inverted_pendulum_controller {

inline constexpr std::size_t kNumWrenchInterfaces = 4;
inline constexpr const char *kCommandInterface = "velocity";
inline constexpr std::array<const char *, kNumWrenchInterfaces>
    WrenchInterfaceNames{"torque.x", "torque.y", "sample_time", "valid"};
inline constexpr std::array<const char *, 6> JointInterfaceNames{
    "position",      "velocity",      "valid",
    "reverse_limit", "forward_limit", "separation_limit"};

enum WrenchInterfaceIndices { TX, TY, SAMPLE_TIME, VALID };
enum JointInterfaceIndices {
  POSITION,
  VELOCITY,
  CALIBRATED,
  REVERSE,
  FORWARD,
  SEPARATION_LIMIT
};

class InvertedPendulumController
    : public controller_interface::ControllerInterface {
public:
  controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State &) override;
  controller_interface::return_type update(const rclcpp::Time &,
                                           const rclcpp::Duration &) override;

private:
  struct JointInterfaces {
    std::array<hardware_interface::LoanedStateInterface *,
               JointInterfaceNames.size()>
        state_handles{};
    hardware_interface::LoanedCommandInterface *command_handle = nullptr;
  };
  struct WrenchInterfaces {
    std::array<hardware_interface::LoanedStateInterface *, kNumWrenchInterfaces>
        handles{};
  };

  bool read_torque(logic::TorqueSample &) const;
  bool read_inputs(logic::Inputs &) const;
  bool send_command(double);

  std::string joint_name_ = "foot_plate_pitch";
  double ankle_torque_projection_ = -1.;
  std::string wrench_source_name_ = "ankle_wrench";
  std::string read_time_name_;
  hardware_interface::LoanedStateInterface *read_time_ = nullptr;
  double previous_read_time_s_ = logic::Unavailable;
  JointInterfaces angle_;
  WrenchInterfaces wrench_interface_;
  std::array<std::string, logic::ButtonCount> button_names_;
  std::array<hardware_interface::LoanedStateInterface *, logic::ButtonCount>
      button_handles_{};

  void reset();
  void apply_configuration(logic::Configuration settings);
  void apply_pending_configuration();

  logic::InvertedPendulumLogic logic_;
  double model_rate_ = 0.;
  logic::Configuration candidate_;
  bool publish_candidate_ = false;

  // The callback owns the write slot, update owns the read slot, and they
  // exchange ownership through the middle slot. The high bit marks new data.
  static constexpr unsigned Pending = 4;
  static_assert(std::atomic<unsigned>::is_always_lock_free);
  std::array<logic::Configuration, 3> configurations_;
  std::atomic<unsigned> middle_slot_{1};
  unsigned write_slot_ = 2;
  unsigned read_slot_ = 0;
  std::atomic<bool> active_{false};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      validate_parameters_;
  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr
      publish_parameters_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr return_to_home_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr activate_pendulum_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr activate_cosine_stability_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr activate_buttons_;
};
} // namespace riser_inverted_pendulum_controller
