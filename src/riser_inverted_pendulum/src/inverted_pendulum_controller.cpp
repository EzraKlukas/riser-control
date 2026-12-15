#include "riser_inverted_pendulum/inverted_pendulum_controller.hpp"
#include "riser_inverted_pendulum/inverted_pendulum_logic.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <controller_interface/controller_interface_base.hpp>
#include <fstream>
#include <hardware_interface/component_parser.hpp>
#include <hardware_interface/introspection.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>

namespace riser_inverted_pendulum_controller {
using Callback = controller_interface::CallbackReturn;
using Result = controller_interface::return_type;

namespace {
const std::vector<std::string> ModelParameters{
    "lower_pendulum_angle_rad",
    "upper_pendulum_angle_rad",
    "viscosity",
    "gravity",
    "mass",
    "height",
    "max_rate_rad_s",
    "is_male",
    "hard_lower_angle_rad",
    "hard_upper_angle_rad",
    "time_torque_damping_s",
    "torque_delay_ms",
    "home_position_rad",
    "cosine_stability_center_rad",
    "cosine_stability_half_width_rad",
    "cosine_stability_strength_rad",
    "max_acceleration_rad_s2",
    "feed_forward",
    "button_torque_gain"};

logic::Parameters
model_parameters(const std::vector<rclcpp::Parameter> &current,
                 const std::vector<rclcpp::Parameter> &changes = {}) {
  auto values = current;
  for (const auto &change : changes) {
    const auto found = std::find(ModelParameters.begin(), ModelParameters.end(),
                                 change.get_name());
    if (found != ModelParameters.end())
      values[found - ModelParameters.begin()] = change;
  }

  logic::Parameters parameters;
  parameters.lower_pendulum_angle_rad = values[0].as_double();
  parameters.upper_pendulum_angle_rad = values[1].as_double();
  parameters.viscosity = values[2].as_double();
  parameters.gravity = values[3].as_double();
  parameters.mass = values[4].as_double();
  parameters.height = values[5].as_double();
  parameters.max_rate_rad_s = values[6].as_double();
  parameters.is_male = values[7].as_bool();
  parameters.hard_lower_angle_rad = values[8].as_double();
  parameters.hard_upper_angle_rad = values[9].as_double();
  parameters.time_torque_damping_s = values[10].as_double();
  parameters.torque_delay_ms = values[11].as_int();
  parameters.home_position_rad = values[12].as_double();
  parameters.cosine_stability_center_rad = values[13].as_double();
  parameters.cosine_stability_half_width_rad = values[14].as_double();
  parameters.cosine_stability_strength_rad = values[15].as_double();
  parameters.max_acceleration_rad_s2 = values[16].as_double();
  parameters.feed_forward = values[17].as_bool();
  parameters.button_torque_gain = values[18].as_double();
  return parameters;
}

std::vector<double> read_button_csv(const std::string &path) {
  std::ifstream csv(path);
  if (!csv)
    throw std::invalid_argument("Cannot open button CSV " + path);
  std::vector<double> samples;
  for (std::string row; std::getline(csv, row);) {
    std::size_t end = 0;
    const double torque = std::stod(row, &end);
    if (!std::isfinite(torque) ||
        row.find_first_not_of(" \t\r", end) != std::string::npos)
      throw std::invalid_argument("Expected one finite torque per row in " +
                                  path);
    samples.push_back(torque);
  }
  if (samples.empty() || !csv.eof())
    throw std::invalid_argument("Could not read torque samples from " + path);
  return samples;
}

std::size_t angle_state_count(const std::string &joint_name) {
  return joint_name == "ml_angle" ? JointInterfaceNames.size()
                                  : static_cast<std::size_t>(SEPARATION_LIMIT);
}

double angle_rate_limit(
    const std::vector<hardware_interface::HardwareInfo> &components,
    const std::string &joint_name) {
  for (const auto &component : components) {
    for (const auto &joint : component.joints) {
      if (joint.name != joint_name)
        continue;
      const auto has = [](const auto &interfaces, const char *name) {
        return std::any_of(
            interfaces.begin(), interfaces.end(),
            [name](const auto &iface) { return iface.name == name; });
      };
      if (!has(joint.command_interfaces, "velocity") ||
          !std::all_of(JointInterfaceNames.begin(),
                       JointInterfaceNames.begin() +
                           angle_state_count(joint_name),
                       [&](const auto *name) {
                         return has(joint.state_interfaces, name);
                       }))
        throw std::invalid_argument(
            "Missing calibrated angular velocity contract for " + joint_name);
      const double rate = std::stod(joint.parameters.at("velocity_limit"));
      if (std::isfinite(rate) && rate > 0.)
        return rate;
      throw std::invalid_argument(
          "Invalid angular velocity_limit in robot description");
    }
  }
  throw std::invalid_argument("Missing angular resource " + joint_name);
}
} // namespace

controller_interface::InterfaceConfiguration
InvertedPendulumController::state_interface_configuration() const {
  std::vector<std::string> names;
  for (std::size_t i = 0; i < angle_state_count(joint_name_); ++i)
    names.push_back(joint_name_ + "/" + JointInterfaceNames[i]);
  for (const auto *name : WrenchInterfaceNames)
    names.push_back(wrench_source_name_ + "/" + name);
  if (!read_time_name_.empty())
    names.push_back(read_time_name_);
  for (const auto &name : button_names_)
    if (!name.empty())
      names.push_back(name);
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          names};
}

controller_interface::InterfaceConfiguration
InvertedPendulumController::command_interface_configuration() const {
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
          {joint_name_ + "/velocity"}};
}

Callback InvertedPendulumController::on_init() {
  reset();
  try {
    const logic::Parameters defaults;
    auto_declare<std::string>("mode", "footplate");
    auto_declare<std::string>("read_time_interface", "");
    auto_declare<std::string>("button_1_csv_path",
                              ament_index_cpp::get_package_share_directory(
                                  "riser_inverted_pendulum") +
                                  "/config/button_negative.csv");
    auto_declare<std::int64_t>("button_cooldown_cycles", 50);
    auto_declare("button_torque_gain", defaults.button_torque_gain);
    auto_declare("time_torque_damping_s", defaults.time_torque_damping_s);
    auto_declare("torque_delay_ms", defaults.torque_delay_ms);
    auto_declare("home_position_rad", defaults.home_position_rad);
    auto_declare("cosine_stability_center_rad",
                 defaults.cosine_stability_center_rad);
    auto_declare("cosine_stability_half_width_rad",
                 defaults.cosine_stability_half_width_rad);
    auto_declare("cosine_stability_strength_rad",
                 defaults.cosine_stability_strength_rad);
    auto_declare("lower_pendulum_angle_rad", defaults.lower_pendulum_angle_rad);
    auto_declare("upper_pendulum_angle_rad", defaults.upper_pendulum_angle_rad);
    auto_declare("viscosity", defaults.viscosity);
    auto_declare("gravity", defaults.gravity);
    auto_declare("mass", defaults.mass);
    auto_declare("height", defaults.height);
    auto_declare("max_rate_rad_s", defaults.max_rate_rad_s);
    auto_declare("max_acceleration_rad_s2", defaults.max_acceleration_rad_s2);
    auto_declare("is_male", defaults.is_male);
    auto_declare("hard_lower_angle_rad", defaults.hard_lower_angle_rad);
    auto_declare("hard_upper_angle_rad", defaults.hard_upper_angle_rad);
    auto_declare("feed_forward", defaults.feed_forward);
    validate_parameters_ = get_node()->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &parameters) {
          rcl_interfaces::msg::SetParametersResult result;
          publish_candidate_ = false;
          for (const auto &parameter : parameters) {
            const auto &name = parameter.get_name();
            if (name == "hard_lower_angle_rad" ||
                name == "hard_upper_angle_rad") {
              result.reason = "Set hard angles in the startup parameters";
              return result;
            }
            if (name == "home_position_rad" && logic_.returning_home()) {
              result.reason = "Home position cannot change during a return";
              return result;
            }
            if (name == "feed_forward") {
              if (parameter.get_type() !=
                  rclcpp::ParameterType::PARAMETER_BOOL) {
                result.reason = "feed_forward must be a boolean";
                return result;
              }
              if (logic_.requested_state() != logic::HOLDING &&
                  parameter.as_bool() !=
                      get_node()->get_parameter(name).as_bool()) {
                result.reason =
                    "Feed-forward mode can only change while holding";
                return result;
              }
            }
            // parameters controlling which interfaces we're controlling will
            // require deactivation and reconfiguration.
            if (active_.load() &&
                (name == "mode" || name == "read_time_interface" ||
                 name == "button_1_csv_path" ||
                 name == "button_cooldown_cycles")) {
              result.reason = "Deactivate and reconfigure to change interfaces "
                              "or button settings";
              return result;
            }
            publish_candidate_ |=
                std::find(ModelParameters.begin(), ModelParameters.end(),
                          name) != ModelParameters.end();
          }
          if (publish_candidate_) {
            const auto settings = model_parameters(
                get_node()->get_parameters(ModelParameters), parameters);
            if (const auto *error = logic::InvertedPendulumLogic::prepare(
                    settings, candidate_)) {
              result.reason = error;
              return result;
            }
          }
          result.successful = true;
          return result;
        });
    publish_parameters_ = get_node()->add_post_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &) {
          if (publish_candidate_) {
            configurations_[write_slot_] = candidate_;
            write_slot_ =
                middle_slot_.exchange(write_slot_ | Pending) & ~Pending;
          }
        });
    return_to_home_ = get_node()->create_service<std_srvs::srv::Trigger>(
        "~/return_to_home",
        [this](std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
          response->success = logic_.set_state(logic::RETURN_TO_HOME);
        });
    activate_pendulum_ = get_node()->create_service<std_srvs::srv::Trigger>(
        "~/activate_pendulum",
        [this](std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
          response->success = logic_.set_state(logic::PENDULUM_ACTIVE);
        });
    activate_cosine_stability_ =
        get_node()->create_service<std_srvs::srv::Trigger>(
            "~/activate_cosine_stability",
            [this](std_srvs::srv::Trigger::Request::SharedPtr,
                   std_srvs::srv::Trigger::Response::SharedPtr response) {
              response->success = logic_.set_state(logic::COSINE_STABILITY);
            });
    activate_buttons_ = get_node()->create_service<std_srvs::srv::Trigger>(
        "~/activate_buttons",
        [this](std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr response) {
          response->success = logic_.set_state(logic::BUTTONS);
        });
  } catch (const std::exception &error) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

Callback
InvertedPendulumController::on_configure(const rclcpp_lifecycle::State &) {
  try {
    const auto node = get_node();
    read_time_name_ = node->get_parameter("read_time_interface").as_string();
    const auto mode = node->get_parameter("mode").as_string();
    if (mode == "footplate") {
      joint_name_ = "foot_plate_pitch";
      // Toes-up pitch is about the negative ankle X axis. Project the
      // measured torque first so the model can subtract the reaction once.
      ankle_torque_projection_ = -1.;
    } else if (mode == "backboard") {
      joint_name_ = "backboard_pitch";
      ankle_torque_projection_ = 1.;
    } else if (mode == "ml") {
      joint_name_ = "ml_angle";
      ankle_torque_projection_ = 1.;
    } else {
      throw std::invalid_argument(
          "mode must select footplate, backboard or ml");
    }
    logic::Configuration settings;
    if (const auto *error = logic::InvertedPendulumLogic::prepare(
            model_parameters(node->get_parameters(ModelParameters)),
            settings)) {
      RCLCPP_ERROR(node->get_logger(), "%s", error);
      return Callback::ERROR;
    }
    const auto components =
        hardware_interface::parse_control_resources_from_urdf(
            get_robot_description());
    model_rate_ = angle_rate_limit(components, joint_name_);
    button_names_.fill({});
    for (const auto &component : components) {
      for (const auto &sensor : component.sensors) {
        if (sensor.name != "digital_inputs")
          continue;
        for (std::size_t i = 0; i < button_names_.size(); ++i) {
          const auto channel = "button_" + std::to_string(i + 1);
          if (std::any_of(
                  sensor.state_interfaces.begin(),
                  sensor.state_interfaces.end(),
                  [&](const auto &state) { return state.name == channel; }))
            button_names_[i] = sensor.name + "/" + channel;
        }
      }
    }
    const auto csv = node->get_parameter("button_1_csv_path").as_string();
    const auto cooldown =
        node->get_parameter("button_cooldown_cycles").as_int();
    if (cooldown <= 0)
      throw std::invalid_argument("Button cooldown must be positive");
    const bool button_available =
        !button_names_[logic::TorqueButtonIndex].empty();
    logic_.configure_button(button_available && !csv.empty()
                                ? read_button_csv(csv)
                                : std::vector<double>{},
                            cooldown);
    apply_configuration(settings);
    // Controller manager samples these doubles after synchronous updates.
    if (!is_async()) {
      logic_.for_each_introspection_value(
          [this](const char *name, const double *value) {
            REGISTER_ROS2_CONTROL_INTROSPECTION(name, value)
          });
    }
    RCLCPP_INFO(node->get_logger(), "%s velocity cap %.6f rad/s",
                joint_name_.c_str(), logic_.configuration().max_rate_rad_s);
  } catch (const std::exception &error) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", error.what());
    return Callback::ERROR;
  }
  return Callback::SUCCESS;
}

Callback
InvertedPendulumController::on_activate(const rclcpp_lifecycle::State &) {
  reset();
  active_.store(true);
  {
    for (std::size_t component = 0; component < angle_state_count(joint_name_);
         ++component) {
      const auto name = joint_name_ + "/" + JointInterfaceNames[component];
      const auto found = std::find_if(
          state_interfaces_.begin(), state_interfaces_.end(),
          [&](const auto &interface) { return interface.get_name() == name; });
      if (found == state_interfaces_.end()) { // means the search failed.
        RCLCPP_ERROR(get_node()->get_logger(), "Missing state interface %s",
                     name.c_str());
        reset();
        return Callback::ERROR;
      }
      angle_.state_handles[component] = &*found;
    }
    const auto command_interface_name = joint_name_ + "/" + kCommandInterface;
    const auto found =
        std::find_if(command_interfaces_.begin(), command_interfaces_.end(),
                     [&](const auto &interface) {
                       return interface.get_name() == command_interface_name;
                     });
    if (found == command_interfaces_.end()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Missing command interface %s",
                   command_interface_name.c_str());
      reset();
      return Callback::ERROR;
    }
    angle_.command_handle = &*found;
  }
  for (std::size_t component = 0; component < WrenchInterfaceNames.size();
       ++component) {
    const auto wrench_interface_name =
        wrench_source_name_ + "/" + WrenchInterfaceNames[component];
    const auto found =
        std::find_if(state_interfaces_.begin(), state_interfaces_.end(),
                     [&](const auto &interface) {
                       return interface.get_name() == wrench_interface_name;
                     });
    if (found == state_interfaces_.end()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Missing wrench interface %s",
                   wrench_interface_name.c_str());
      reset();
      return Callback::ERROR;
    }
    wrench_interface_.handles[component] = &*found;
  }
  for (std::size_t i = 0; i < button_names_.size(); ++i) {
    const auto &name = button_names_[i];
    if (name.empty())
      continue;
    const auto found = std::find_if(
        state_interfaces_.begin(), state_interfaces_.end(),
        [&](const auto &interface) { return interface.get_name() == name; });
    if (found == state_interfaces_.end()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Missing state interface %s",
                   name.c_str());
      reset();
      return Callback::ERROR;
    }
    button_handles_[i] = &*found;
  }
  if (!read_time_name_.empty()) {
    const auto found =
        std::find_if(state_interfaces_.begin(), state_interfaces_.end(),
                     [&](const auto &interface) {
                       return interface.get_name() == read_time_name_;
                     });
    if (found == state_interfaces_.end()) {
      reset();
      return Callback::ERROR;
    }
    read_time_ = &*found;
    previous_read_time_s_ =
        read_time_->get_optional(1).value_or(logic::Unavailable);
  }

  if (angle_.state_handles[CALIBRATED]->get_optional(1).value_or(0) != 1) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s is not calibrated",
                 joint_name_.c_str());
    reset();
    return Callback::FAILURE;
  }
  if (!send_command(0.)) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "Could not initialize angular velocity command");
    reset();
    return Callback::ERROR;
  }
  apply_pending_configuration();
  if (const auto *error = logic_.activate()) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", error);
    reset();
    return Callback::FAILURE;
  }
  return Callback::SUCCESS;
}

Callback
InvertedPendulumController::on_deactivate(const rclcpp_lifecycle::State &) {
  const bool sent = !angle_.command_handle || send_command(0.);
  reset();
  return sent ? Callback::SUCCESS : Callback::ERROR;
}

Callback
InvertedPendulumController::on_cleanup(const rclcpp_lifecycle::State &) {
  reset();
  if (!is_async()) {
    logic_.for_each_introspection_value(
        [this](const char *name, const double *) {
          stats_registrations_.remove(get_name() + "." + name);
        });
  }
  return Callback::SUCCESS;
}

bool InvertedPendulumController::read_torque(
    logic::TorqueSample &sample) const {
  std::array<double, kNumWrenchInterfaces> values{};
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (!wrench_interface_.handles[i])
      return false;
    const auto value = wrench_interface_.handles[i]->get_optional(1);
    if (!value)
      return false;
    values[i] = *value;
  }
  if (values[VALID] != 0. && values[VALID] != 1.)
    return false;
  sample.T_x = values[TX];
  sample.T_y = values[TY];
  sample.sample_time_s = values[SAMPLE_TIME];
  sample.valid = values[VALID];
  return true;
}

bool InvertedPendulumController::read_inputs(logic::Inputs &inputs) const {
  const auto position = angle_.state_handles[POSITION]->get_optional(1);
  const auto velocity = angle_.state_handles[VELOCITY]->get_optional(1);
  if (!position || !velocity ||
      angle_.state_handles[CALIBRATED]->get_optional(1).value_or(0) != 1)
    return false;
  inputs.angle.position = *position;
  inputs.angle.velocity = *velocity;
  inputs.reverse_limit =
      angle_.state_handles[REVERSE]->get_optional(1).value_or(1) != 0;
  inputs.forward_limit =
      angle_.state_handles[FORWARD]->get_optional(1).value_or(1) != 0;
  if (const auto *separation = angle_.state_handles[SEPARATION_LIMIT]) {
    const auto value = separation->get_optional(1);
    if (!value || (*value != 0. && *value != 1.))
      return false;
    inputs.separation_limit = *value == 1.;
  }
  for (std::size_t i = 0; i < button_handles_.size(); ++i) {
    if (const auto *handle = button_handles_[i]) {
      const auto value = handle->get_optional(1);
      if (value && (*value == 0. || *value == 1.))
        inputs.buttons[i] = *value == 1.;
    }
  }
  inputs.ankle_torque_projection = ankle_torque_projection_;
  return read_torque(inputs.ankle_wrench);
}

bool InvertedPendulumController::send_command(double command) {
  return angle_.command_handle->set_value(command);
}

void InvertedPendulumController::reset() {
  logic_.deactivate();
  angle_ = {};
  wrench_interface_ = {};
  button_handles_.fill(nullptr);
  read_time_ = nullptr;
  previous_read_time_s_ = logic::Unavailable;
  active_.store(false);
}

void InvertedPendulumController::apply_configuration(
    logic::Configuration settings) {
  // The configured joint determines the torque axis, including after live
  // tuning.
  settings.ml = joint_name_ == "ml_angle";
  settings.ap = !settings.ml;
  logic_.apply(settings, model_rate_);
}

void InvertedPendulumController::apply_pending_configuration() {
  if (middle_slot_.load() & Pending) {
    read_slot_ = middle_slot_.exchange(read_slot_) & ~Pending;
    apply_configuration(configurations_[read_slot_]);
  }
}

Result InvertedPendulumController::update(const rclcpp::Time &time,
                                          const rclcpp::Duration &period) {
  // translate from state interfaces to well-packed logical structs.
  logic::Inputs inputs;
  if (!read_inputs(inputs)) {
    logic_.clear_introspection();
    send_command(0.);
    return Result::ERROR;
  }
  // call logic update function with latest state update.
  double dt = period.seconds();
  if (read_time_) {
    const double acquired =
        read_time_->get_optional(1).value_or(logic::Unavailable);
    dt = acquired - previous_read_time_s_;
    previous_read_time_s_ = acquired;
  }
  // Observe the request first so its preceding parameter changes are applied.
  const auto requested = logic_.requested_state();
  apply_pending_configuration();
  const auto result = logic_.update(inputs, time.seconds(), dt, requested);
  // translate commands back from abstracted logic to ros2 command interfaces.
  if (!send_command(result.velocity_command)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Could not send velocity command.");
    return Result::ERROR;
  }
  if (result.error)
    return Result::ERROR;
  return Result::OK;
}

} // namespace riser_inverted_pendulum_controller

PLUGINLIB_EXPORT_CLASS(
    riser_inverted_pendulum_controller::InvertedPendulumController,
    controller_interface::ControllerInterface)
