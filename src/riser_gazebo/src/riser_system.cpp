// Direct physical pitch torques with removed
// stage/rod dynamics reduced onto pitch.
// No physical pitch-joint position/velocity resets are used.
#include "riser_gazebo/force_plate_state.hpp"
#include "riser_gazebo/physics_clock.hpp"
#include "riser_gazebo/reference_mapping.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <gz/msgs/uint32.pb.h>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>
#include <gz_ros2_control/gz_system_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace riser_gazebo {

constexpr std::size_t kPublicJointCount = PublicJointCount;
constexpr std::size_t kAngularInterfaceCount = AngularCount;
constexpr std::size_t kLinearInterfaceCount = ActuatorCount;

using ReturnType = hardware_interface::return_type;

// Loaded by gz_ros2_control through pluginlib, rather than directly by Gazebo.
// That wrapper reads state/updates controllers in PostUpdate and calls write in
// PreUpdate. This class implements hardware callbacks, not Gazebo update hooks.
class AngularSystem final : public gz_ros2_control::GazeboSimSystemInterface {
  sim::EntityComponentManager *ecm_ = nullptr;
  sim::Entity model_entity_ = sim::kNullEntity;
  double read_time_s_ = std::numeric_limits<double>::quiet_NaN();

  const PhysicsClock &physics_clock() const {
    const auto *clock = ecm_->Component<PhysicsClockComponent>(model_entity_);
    if (!clock)
      throw std::runtime_error("Missing RISER physics clock context");
    return clock->Data();
  }
  // Public angles use radians, actuator strokes use metres from neutral.
  // Only ML couples two physical joints.
  inline static constexpr auto &public_joint_names_ = kin::CommandJointNames;
  // Physical indices: 0/1 are revolute pitch joints; 2/3 are prismatic slides.
  std::array<std::string, 4> physical_joint_names_{
      {"backboard_pitch", "foot_plate_pitch", "torso_lateral", "hip_lateral"}};
  std::array<sim::Entity, 4> physical_joints_{};
  // State/reference arrays use PublicJoint indices. Commands have separate
  // angular/actuator storage; physical reference arrays use kin::AxisIndex.
  std::array<double, kPublicJointCount> position_{}, velocity_{}, effort_{},
      reference_position_{}, reference_velocity_{};

  // Position and velocity commands for both representations.
  std::array<double, kAngularInterfaceCount> angular_position_command_{};
  std::array<double, kAngularInterfaceCount> angular_velocity_command_{};
  std::array<double, kLinearInterfaceCount> actuator_position_command_{};
  std::array<double, kLinearInterfaceCount> actuator_velocity_command_{};
  std::array<double, kLinearInterfaceCount> limit_switch_lower_{},
      limit_switch_upper_{};
  std::array<double, AngularCount> angular_position_{}, angular_velocity_{},
      angular_valid_{}, angular_reverse_{}, angular_forward_{};
  kin::Coordinates calibration_midpoint_{}, calibration_half_travel_{},
      angle_zero_{};
  bool calibrated_ = false;
  unsigned enabled_motors_ = 0, enabled_angles_ = 0;
  double motor_ready_ = 2, feedback_valid_ = 0;
  std::atomic<unsigned> valid_angles_{0};
  std::array<double, ActuatorCount> limit_switch_offsets_{};
  std::array<double, kPublicJointCount> position_lower_limits_{},
      position_upper_limits_{}, velocity_limits_{};
  std::array<double, 4>
      drive_effort_{}; // Pitch torques [N m], slide forces [N].
  double ml_max_separation_m_ = 0.;
  double ml_separation_limit_ = 0.;
  ReferenceMapping reference_mapping_;
  // Canonical mapping order: frame pitch, torso slide, hip slide, foot pitch.
  kin::Coordinates physical_position_{}, physical_velocity_{},
      measured_jacobian_{};
  kin::Coordinates physical_reference_position_{},
      physical_reference_velocity_{};
  kin::Coordinates neutral_cad_{};
  bool references_seeded_ = false;
  sensor_msgs::msg::JointState physical_msg_;
  int64_t last_state_publish_ns_ = -1;
  double physical_state_rate_hz_ = 100;
  static constexpr size_t physical_count_ = 4;
  double lateral_kp_ = 0, lateral_kd_ = 0, lateral_force_limit_ = 0;
  struct ReducedSample {
    double angle, inertia, inertia_derivative, gravity_torque, damping;
  };
  std::array<std::vector<ReducedSample>, 2> reduced_pitch_tables_;
  std::array<double, 2> pitch_kp_{}, pitch_kd_{}, pitch_torque_limits_{},
      previous_pitch_velocity_{};
  bool previous_pitch_velocity_valid_ = false;

  // Tables are validated as uniformly spaced during initSim. Clamp to the
  // table domain and linearly interpolate each reduced-dynamics coefficient.
  ReducedSample interpolate_pitch_dynamics(size_t axis_index,
                                           double angle) const {
    const auto &table = reduced_pitch_tables_[axis_index];
    const double step = table[1].angle - table[0].angle;
    const double index = std::clamp((angle - table.front().angle) / step, 0.,
                                    double(table.size() - 1));
    const size_t sample_index = std::min(size_t(index), table.size() - 2);
    const double fraction = index - sample_index;
    const auto &left = table[sample_index];
    const auto &right = table[sample_index + 1];
    return {angle, left.inertia + fraction * (right.inertia - left.inertia),
            left.inertia_derivative +
                fraction * (right.inertia_derivative - left.inertia_derivative),
            left.gravity_torque +
                fraction * (right.gravity_torque - left.gravity_torque),
            left.damping + fraction * (right.damping - left.damping)};
  }
  // Add the effects of the pitch stages/rods omitted from the Gazebo model.
  // The actuator servo effort was already clamped; these passive terms are
  // added afterward, including while the hardware component is inactive.
  void apply_pitch_efforts(double step_seconds) {
    for (size_t axis_index = 0; axis_index < 2; ++axis_index) {
      const double angle = joint_state(axis_index),
                   angular_velocity = joint_state(axis_index, true);
      if (!std::isfinite(angle) || !std::isfinite(angular_velocity))
        throw std::domain_error("Nonfinite direct pitch state");
      const double acceleration =
          previous_pitch_velocity_valid_
              ? (angular_velocity - previous_pitch_velocity_[axis_index]) /
                    step_seconds
              : 0.;
      // Tables retain saved-CAD coordinates, while Gazebo joints now measure
      // from vertical/flat neutral. A constant offset does not change rates.
      const auto axis = axis_index == 0 ? kin::FramePitch : kin::FootPitch;
      const auto sample =
          interpolate_pitch_dynamics(axis_index, angle + neutral_cad_[axis]);
      // M(q) qdd + 1/2 M'(q) qd^2 + D(q) qd - Qg(q): the
      // complete planar contribution of the removed audited stage and rod.
      // Acceleration feedback is delayed by one physics step. This numerical
      // approximation is quantified in the historical runtime validation.
      set_joint_effort(axis_index, drive_effort_[axis_index] -
                                       sample.inertia * acceleration -
                                       .5 * sample.inertia_derivative *
                                           angular_velocity * angular_velocity -
                                       sample.damping * angular_velocity +
                                       sample.gravity_torque);
      previous_pitch_velocity_[axis_index] = angular_velocity;
    }
    previous_pitch_velocity_valid_ = true;
  }

  bool state_ready_ = false, active_ = false;
  int64_t last_write_ns_ = -1;
  // prepare() can run on the service thread. perform() and write() run on
  // the simulation thread, which also owns the references and commands.
  std::atomic<kin::CommandClaim> command_claim_{};
  static_assert(std::atomic<kin::CommandClaim>::is_always_lock_free);
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_pub_;

  const std::array<std::string, 2> force_plate_names_{"left_force_plate",
                                                      "right_force_plate"};
  std::array<std::shared_ptr<ForcePlateState>, 2> force_plates_{
      std::make_shared<ForcePlateState>(), std::make_shared<ForcePlateState>()};
  std::array<double, 2> force_plate_timeouts_{};
  inline static constexpr std::array button_names_{
      "button_1", "button_2", "button_3", "button_4"};
  std::array<double, button_names_.size()> digital_inputs_{};
  std::atomic<uint32_t> digital_mask_{0};
  gz::transport::Node transport_;

  double
  hardware_parameter(const hardware_interface::HardwareInfo &hardware_info,
                     const std::string &parameter_name) {
    return std::stod(hardware_info.hardware_parameters.at(parameter_name));
  }

  // Read Gazebo's first DOF; all four physical joints have one DOF.
  double joint_state(size_t axis_index, bool read_velocity = false) const {
    if (read_velocity) {
      auto component = ecm_->Component<sim::components::JointVelocity>(
          physical_joints_[axis_index]);
      if (!component || component->Data().empty())
        throw std::runtime_error("Missing joint velocity");
      return component->Data()[0];
    }
    auto component = ecm_->Component<sim::components::JointPosition>(
        physical_joints_[axis_index]);
    if (!component || component->Data().empty())
      throw std::runtime_error("Missing joint position");
    return component->Data()[0];
  }
  // JointForceCmd means torque for a revolute joint, force for a prismatic one.
  // Physics integrates this effort; no position or velocity is reset here.
  void set_joint_effort(size_t joint, double effort) {
    auto component = ecm_->Component<sim::components::JointForceCmd>(
        physical_joints_[joint]);
    if (component)
      component->Data() = {effort};
    else
      ecm_->CreateComponent(physical_joints_[joint],
                            sim::components::JointForceCmd({effort}));
  }
  void zero_drive_efforts() {
    for (size_t axis_index = 0; axis_index < physical_count_; ++axis_index)
      set_joint_effort(axis_index, 0);
    drive_effort_.fill(0);
  }

  void seed_references() {
    reference_position_ = position_;
    reference_velocity_.fill(0);
    physical_reference_position_ = physical_position_;
    physical_reference_velocity_.fill(0);
    reference_position_[Ml] = angular_position_[Ml];
    std::copy_n(angular_position_.begin(), AngularCount,
                angular_position_command_.begin());
    angular_velocity_command_.fill(0);
    for (std::size_t axis = 0; axis < ActuatorCount; ++axis)
      actuator_position_command_[axis] = position_[PublicForAxis[axis]];
    actuator_velocity_command_.fill(0);
    references_seeded_ = true;
  }

  void update_references(kin::CommandClaim claim, double step_seconds) {
    const auto mode = claim.mode;
    PublicCoordinates commands{};
    if (angular(mode)) {
      const auto &source = velocity(mode) ? angular_velocity_command_
                                          : angular_position_command_;
      std::copy(source.begin(), source.end(), commands.begin());
      commands[FootPlate] *= kin::kFootPitchMechanismSign;
      if (!velocity(mode)) {
        commands[Backboard] += angle_zero_[kin::FramePitch];
        commands[FootPlate] += angle_zero_[kin::FootPitch];
      }
    } else {
      const auto &source = velocity(mode) ? actuator_velocity_command_
                                          : actuator_position_command_;
      for (std::size_t axis = 0; axis < ActuatorCount; ++axis)
        commands[PublicForAxis[axis]] = source[axis];
    }
    if (velocity(mode)) {
      // A velocity controller can keep commanding outward after a switch.
      // Stop that coordinate and keep inward commands available for recovery.
      constexpr std::array<std::size_t, ActuatorCount> angular_coordinate{
          Backboard, Ml, Ml, FootPlate};
      for (std::size_t axis = 0; axis < ActuatorCount; ++axis) {
        const auto coordinate =
            angular(mode) ? angular_coordinate[axis] : PublicForAxis[axis];
        auto &command = commands[coordinate];
        const double stroke_direction =
            angular(mode) ? measured_jacobian_[axis] * command : command;
        if ((limit_switch_lower_[axis] && stroke_direction < 0.) ||
            (limit_switch_upper_[axis] && stroke_direction > 0.))
          command = 0.;
      }
    }
    // Steps 0 / 0.5 / 1 live in ReferenceMapping::update:
    // validate/integrate native commands once, convert with f^-1 and J, and
    // recheck both coordinate systems. Failure leaves references unchanged.
    auto next_position = reference_position_;
    auto next_velocity = reference_velocity_;
    auto next_physical = physical_reference_position_;
    auto next_physical_velocity = physical_reference_velocity_;
    if (reference_mapping_.update(mode, commands, step_seconds, next_position,
                                  next_velocity, next_physical,
                                  next_physical_velocity, claim.joints,
                                  angle_zero_) != kin::Error::None)
      throw std::domain_error("Invalid or out-of-bounds mapped reference");

    for (std::size_t axis = 0; axis < ActuatorCount; ++axis) {
      const auto joint = PublicForAxis[axis];
      const double advance = next_position[joint] - reference_position_[joint];
      constexpr double tolerance = 1e-10; // metres; mapping roundoff only
      if ((limit_switch_lower_[axis] && advance < -tolerance) ||
          (limit_switch_upper_[axis] && advance > tolerance))
        throw std::domain_error(std::string(public_joint_names_[joint]) +
                                " reference advances into active limit switch");
    }
    reference_position_ = next_position;
    reference_velocity_ = next_velocity;
    physical_reference_position_ = next_physical;
    physical_reference_velocity_ = next_physical_velocity;
  }

public:
  bool initSim(rclcpp::Node::SharedPtr &node, // is node the cm?
               std::map<std::string, sim::Entity> &gazebo_joints,
               const hardware_interface::HardwareInfo &hardware_info,
               sim::EntityComponentManager &ecm, unsigned int) override {
    hardware_interface::HardwareComponentInterfaceParams params;
    params.hardware_info = hardware_info;
    if (hardware_interface::SystemInterface::on_init(params) !=
        hardware_interface::CallbackReturn::SUCCESS)
      return false;
    nh_ = node;
    ecm_ = &ecm;
    try {
      const auto digital = std::find_if(
          hardware_info.sensors.begin(), hardware_info.sensors.end(),
          [](const auto &sensor) { return sensor.name == "digital_inputs"; });
      if (hardware_info.sensors.size() != force_plates_.size() + 1 ||
          digital == hardware_info.sensors.end() ||
          !digital->command_interfaces.empty() ||
          digital->state_interfaces.size() != button_names_.size())
        throw std::runtime_error("Expected digital inputs and two force plates");
      for (std::size_t i = 0; i < button_names_.size(); ++i)
        if (digital->state_interfaces[i].name != button_names_[i])
          throw std::runtime_error("Invalid digital input declaration");
      if (!transport_.Subscribe<gz::msgs::UInt32>(
              "/riser/digital_inputs",
              [this](const gz::msgs::UInt32 &msg) {
                if (msg.data() < (1u << button_names_.size()))
                  digital_mask_.store(msg.data(), std::memory_order_relaxed);
              }))
        throw std::runtime_error("Could not subscribe to Gazebo digital inputs");
      for (std::size_t i = 0; i < force_plates_.size(); ++i) {
        const auto sensor =
            std::find_if(hardware_info.sensors.begin(),
                         hardware_info.sensors.end(), [&](const auto &entry) {
                           return entry.name == force_plate_names_[i];
                         });
        if (sensor == hardware_info.sensors.end() ||
            !sensor->command_interfaces.empty() ||
            sensor->state_interfaces.size() !=
                ForcePlateState::InterfaceNames.size())
          throw std::runtime_error("Invalid force-plate sensor declaration");
        for (std::size_t j = 0; j < ForcePlateState::InterfaceNames.size(); ++j)
          if (sensor->state_interfaces[j].name !=
              ForcePlateState::InterfaceNames[j])
            throw std::runtime_error("Invalid force-plate state interface");
        force_plate_timeouts_[i] =
            std::stod(sensor->parameters.at("sample_timeout"));
        if (!std::isfinite(force_plate_timeouts_[i]) ||
            force_plate_timeouts_[i] <= 0)
          throw std::runtime_error("Invalid force-plate sample timeout");
        // Capture the cache by ownership: callbacks cannot outlive its storage.
        if (!transport_.Subscribe<gz::msgs::Wrench>(
                sensor->parameters.at("gz_topic"),
                [state = force_plates_[i]](const gz::msgs::Wrench &message) {
                  state->receive(message);
                }))
          throw std::runtime_error("Could not subscribe to force-plate sensor");
      }
      // Resolve all four physical Gazebo joints, including the two slides
      // whose actuator resources are separately exported below.
      for (size_t axis_index = 0; axis_index < physical_count_; ++axis_index) {
        physical_joints_[axis_index] =
            gazebo_joints.at(physical_joint_names_[axis_index]);
        if (!ecm.Component<sim::components::JointPosition>(
                physical_joints_[axis_index]))
          ecm.CreateComponent(physical_joints_[axis_index],
                              sim::components::JointPosition());
        if (!ecm.Component<sim::components::JointVelocity>(
                physical_joints_[axis_index]))
          ecm.CreateComponent(physical_joints_[axis_index],
                              sim::components::JointVelocity());
      }
      model_entity_ =
          ecm.Component<sim::components::ParentEntity>(physical_joints_[0])
              ->Data();
      if (!ecm.Component<PhysicsClockComponent>(model_entity_))
        throw std::runtime_error(
            "AngularSystem requires riser_gazebo::PhysicsClockControlPlugin");
      // Pitch stages are represented by dynamics tables, not linear joints.
      for (size_t axis_index = 0; axis_index < 2; ++axis_index) {
        const std::string prefix = axis_index == 0 ? "top_" : "bottom_";
        std::istringstream table_stream(
            hardware_info.hardware_parameters.at(prefix + "reduced_table"));
        ReducedSample sample;
        while (table_stream >> sample.angle >> sample.inertia >>
               sample.inertia_derivative >> sample.gravity_torque >>
               sample.damping) {
          if (!std::isfinite(sample.angle) || !std::isfinite(sample.inertia) ||
              !std::isfinite(sample.inertia_derivative) ||
              !std::isfinite(sample.gravity_torque) ||
              !std::isfinite(sample.damping) || sample.inertia < 0 ||
              sample.damping < 0)
            throw std::runtime_error("Invalid reduced dynamics");
          reduced_pitch_tables_[axis_index].push_back(sample);
        }
        const auto &table = reduced_pitch_tables_[axis_index];
        if (!table_stream.eof() || table.size() < 2)
          throw std::runtime_error("Malformed reduced dynamics table");
        const double step = table[1].angle - table[0].angle;
        if (step <= 0)
          throw std::runtime_error("Invalid reduced dynamics grid");
        for (size_t sample_index = 1; sample_index < table.size();
             ++sample_index)
          if (std::abs(table[sample_index].angle -
                       table[sample_index - 1].angle - step) > 1e-10)
            throw std::runtime_error("Nonuniform reduced dynamics grid");
        pitch_kp_[axis_index] =
            hardware_parameter(hardware_info, prefix + "pitch_kp");
        pitch_kd_[axis_index] =
            hardware_parameter(hardware_info, prefix + "pitch_kd");
        pitch_torque_limits_[axis_index] =
            hardware_parameter(hardware_info, prefix + "pitch_max_torque");
        if (!std::isfinite(pitch_kp_[axis_index]) ||
            !std::isfinite(pitch_kd_[axis_index]) ||
            !std::isfinite(pitch_torque_limits_[axis_index]) ||
            pitch_kp_[axis_index] <= 0 || pitch_kd_[axis_index] < 0 ||
            pitch_torque_limits_[axis_index] <= 0)
          throw std::runtime_error("Invalid angular servo gains");
      }
      ml_max_separation_m_ = hardware_parameter(hardware_info, "ml_max_separation_m");
      if (!std::isfinite(ml_max_separation_m_) || ml_max_separation_m_ <= 0.)
        throw std::runtime_error("Invalid ML separation limit");
      lateral_kp_ = hardware_parameter(hardware_info, "servo_kp");
      lateral_kd_ = hardware_parameter(hardware_info, "servo_kd");
      lateral_force_limit_ =
          hardware_parameter(hardware_info, "servo_max_force");
      if (!std::isfinite(lateral_kp_) || lateral_kp_ <= 0 ||
          !std::isfinite(lateral_kd_) || lateral_kd_ < 0 ||
          !std::isfinite(lateral_force_limit_) || lateral_force_limit_ <= 0)
        throw std::runtime_error("Invalid lateral servo gains");
      // Angular and actuator limits come from Xacro, in rad and m respectively.
      const auto switch_offset =
          hardware_info.hardware_parameters.find("limit_switch_offset");
      const double default_switch_offset =
          switch_offset == hardware_info.hardware_parameters.end()
              ? 0.003 : std::stod(switch_offset->second);
      const auto spans =
          hardware_info.hardware_parameters.find("motor_switch_spans_m");
      std::istringstream switch_spans(
          spans == hardware_info.hardware_parameters.end() ? "" : spans->second);
      if (hardware_info.joints.size() != kAngularInterfaceCount ||
          hardware_info.gpios.empty() ||
          hardware_info.gpios.size() > kLinearInterfaceCount)
        throw std::runtime_error(
            "Expected three angular joints and one to four actuator GPIOs");
      for (size_t axis_index = 0; axis_index < kAngularInterfaceCount;
           ++axis_index) {
        const auto &resources = hardware_info.joints;
        auto joint = std::find_if(
            resources.begin(), resources.end(), [&](const auto &joint) {
              return joint.name == public_joint_names_[axis_index];
            });
        if (joint == resources.end())
          throw std::runtime_error("Missing public angular joint");
        const double lower = std::stod(joint->parameters.at("lower"));
        const double upper = std::stod(joint->parameters.at("upper"));
        // The reference mapping uses raw joint limits. The footplate resource
        // advertises limits in the public, toes-up-positive coordinate.
        position_lower_limits_[axis_index] =
            axis_index == FootPlate ? kin::kFootPitchMechanismSign * upper
                                    : lower;
        position_upper_limits_[axis_index] =
            axis_index == FootPlate ? kin::kFootPitchMechanismSign * lower
                                    : upper;
        velocity_limits_[axis_index] =
            std::stod(joint->parameters.at("velocity_limit"));
      }
      // Every physical servo still needs its limits, even when the motor
      // is outside the session's ros2_control resource mask.
      std::istringstream motor_limits(
          hardware_info.hardware_parameters.at("motor_limits"));
      enabled_motors_ = 0;
      for (const auto joint : PublicForAxis) {
        if (!(motor_limits >> position_lower_limits_[joint] >>
              position_upper_limits_[joint] >> velocity_limits_[joint]))
          throw std::runtime_error("Malformed motor limits");
        if (std::any_of(hardware_info.gpios.begin(), hardware_info.gpios.end(),
                        [&](const auto &gpio) {
                          return gpio.name == public_joint_names_[joint];
                        }))
          enabled_motors_ |= 1u << joint;
      }
      motor_limits >> std::ws;
      if (!motor_limits.eof() || !enabled_motors_)
        throw std::runtime_error("Invalid motor limits or motor resources");
      enabled_angles_ = angles_for_motors(enabled_motors_);
      Limits limits{};
      for (std::size_t axis = 0; axis < ActuatorCount; ++axis) {
        const auto joint = PublicForAxis[axis];
        const double travel =
            position_upper_limits_[joint] - position_lower_limits_[joint];
        double offset = default_switch_offset;
        if (spans != hardware_info.hardware_parameters.end()) {
          double span;
          if (!(switch_spans >> span))
            throw std::runtime_error("Invalid motor switch spans");
          offset = (travel - span) / 2.;
        }
        if (!std::isfinite(offset) || offset < 0. || 2 * offset >= travel)
          throw std::runtime_error("Invalid limit-switch offset");
        limit_switch_offsets_[axis] = offset;
      }
      for (std::size_t i = 0; i < PublicJointCount; ++i)
        limits[i] = {position_lower_limits_[i], position_upper_limits_[i],
                     velocity_limits_[i]};
      std::istringstream neutral_stream(
          hardware_info.hardware_parameters.at("neutral_cad"));
      for (auto &offset : neutral_cad_)
        if (!(neutral_stream >> offset))
          throw std::runtime_error("Malformed CAD neutral offsets");
      neutral_stream >> std::ws;
      if (!neutral_stream.eof())
        throw std::runtime_error("Extra CAD neutral offsets");
      if (reference_mapping_.configure(
              limits, hardware_info.hardware_parameters.at("ml_anthropometry"),
              neutral_cad_) !=
          kin::Error::None)
        throw std::runtime_error("Invalid actuator/ML mapping configuration");
      for (std::size_t i = 0; i < 2; ++i) {
        const auto axis = i == 0 ? kin::FramePitch : kin::FootPitch;
        const auto &table = reduced_pitch_tables_[i];
        const auto joint = i == 0 ? Backboard : FootPlate;
        if (limits[joint].lower + neutral_cad_[axis] < table.front().angle ||
            limits[joint].upper + neutral_cad_[axis] > table.back().angle)
          RCLCPP_WARN(
              node->get_logger(),
              "%s pitch travel exceeds CAD dynamics table [%g, %g] rad; "
              "using endpoint coefficients outside it until CAD resampling",
              i == 0 ? "Top" : "Bottom", table.front().angle,
              table.back().angle);
      }
      physical_state_rate_hz_ =
          hardware_parameter(hardware_info, "physical_state_rate");
      if (!std::isfinite(physical_state_rate_hz_) ||
          physical_state_rate_hz_ <= 0)
        throw std::runtime_error("Invalid physical state rate");
      // Publish physical joint states separately for TF/inspection. Publishing
      // a state here does not export a ros2_control resource interface for it.
      physical_msg_.name.assign(physical_joint_names_.begin(),
                                physical_joint_names_.begin() +
                                    physical_count_);
      physical_msg_.name.push_back("ml_angle");
      physical_msg_.position.resize(physical_count_ + 1);
      physical_msg_.velocity.resize(physical_count_ + 1);
      state_pub_ = node->create_publisher<sensor_msgs::msg::JointState>(
          "/riser/physical_joint_states", 10);
    } catch (const std::exception &ex) {
      RCLCPP_ERROR(node->get_logger(), "RISER init: %s", ex.what());
      return false;
    }
    return true;
  }
  // Each handle exposes the storage itself, not a copy of its current value.
  std::vector<hardware_interface::StateInterface>
  export_state_interfaces() override {
    std::vector<hardware_interface::StateInterface> interfaces;
    for (std::size_t i = 0; i < AngularCount; ++i) {
      const auto name = public_joint_names_[i];
      interfaces.emplace_back(name, "position", &angular_position_[i]);
      interfaces.emplace_back(name, "velocity", &angular_velocity_[i]);
      interfaces.emplace_back(name, "effort", &effort_[i]);
      interfaces.emplace_back(name, "reverse_limit", &angular_reverse_[i]);
      interfaces.emplace_back(name, "forward_limit", &angular_forward_[i]);
      interfaces.emplace_back(name, "valid", &angular_valid_[i]);
    }
    interfaces.emplace_back(public_joint_names_[Ml], "separation_limit",
                            &ml_separation_limit_);
    for (size_t joint_index = AngularCount; joint_index < kPublicJointCount;
         ++joint_index) {
      if (!(enabled_motors_ & (1u << joint_index)))
        continue;
      interfaces.emplace_back(public_joint_names_[joint_index], "position",
                              &position_[joint_index]);
      interfaces.emplace_back(public_joint_names_[joint_index], "velocity",
                              &velocity_[joint_index]);
      interfaces.emplace_back(public_joint_names_[joint_index], "effort",
                              &effort_[joint_index]);
    }
    for (std::size_t axis = 0; axis < ActuatorCount; ++axis) {
      if (!(enabled_motors_ & (1u << PublicForAxis[axis])))
        continue;
      const auto &name = public_joint_names_[PublicForAxis[axis]];
      interfaces.emplace_back(name, "ready", &motor_ready_);
      interfaces.emplace_back(name, "feedback_valid", &feedback_valid_);
      interfaces.emplace_back(name, "reverse_limit",
                              &limit_switch_lower_[axis]);
      interfaces.emplace_back(name, "forward_limit",
                              &limit_switch_upper_[axis]);
    }
    for (std::size_t i = 0; i < force_plates_.size(); ++i)
      for (std::size_t j = 0; j < ForcePlateState::InterfaceNames.size(); ++j)
        interfaces.emplace_back(force_plate_names_[i],
                                ForcePlateState::InterfaceNames[j],
                                &force_plates_[i]->values()[j]);
    for (std::size_t i = 0; i < button_names_.size(); ++i)
      interfaces.emplace_back("digital_inputs", button_names_[i],
                              &digital_inputs_[i]);
    // Read-cycle metadata is exported independently of the two sensor samples.
    interfaces.emplace_back("RiserSystem", "read_time", &read_time_s_);
    return interfaces;
  }
  // All families are available to claim. A switch selects the one write uses.
  std::vector<hardware_interface::CommandInterface>
  export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> interfaces;
    for (size_t i = 0; i < kAngularInterfaceCount; ++i) {
      if (!(enabled_angles_ & (1u << i)))
        continue;
      interfaces.emplace_back(public_joint_names_[i], "position",
                              &angular_position_command_[i]);
      interfaces.emplace_back(public_joint_names_[i], "velocity",
                              &angular_velocity_command_[i]);
    }
    for (size_t axis = 0; axis < ActuatorCount; ++axis) {
      if (!(enabled_motors_ & (1u << PublicForAxis[axis])))
        continue;
      interfaces.emplace_back(public_joint_names_[PublicForAxis[axis]],
                              "position", &actuator_position_command_[axis]);
      interfaces.emplace_back(public_joint_names_[PublicForAxis[axis]],
                              "velocity", &actuator_velocity_command_[axis]);
      interfaces.emplace_back(public_joint_names_[PublicForAxis[axis]],
                              "calibration_midpoint",
                              &calibration_midpoint_[axis]);
      interfaces.emplace_back(public_joint_names_[PublicForAxis[axis]],
                              "calibration_half_travel",
                              &calibration_half_travel_[axis]);
    }
    return interfaces;
  }
  ReturnType
  prepare_command_mode_switch(const std::vector<std::string> &start,
                              const std::vector<std::string> &stop) override {
    const auto change =
        kin::plan_command_mode_switch(command_claim_.load(), start, stop);
    return change && (!change->reseed ||
                      kin::angles_ready(change->claim, valid_angles_.load()))
               ? ReturnType::OK
               : ReturnType::ERROR;
  }

  ReturnType
  perform_command_mode_switch(const std::vector<std::string> &start,
                              const std::vector<std::string> &stop) override {
    const auto change =
        kin::plan_command_mode_switch(command_claim_.load(), start, stop);
    if (!change || (change->reseed &&
                    !kin::angles_ready(change->claim, valid_angles_.load())))
      return ReturnType::ERROR;
    if (change->reseed) {
      if (change->claim.calibration) {
        calibration_midpoint_.fill(NAN);
        calibration_half_travel_.fill(0);
        invalidate_calibration();
      }
      references_seeded_ = false;
      if (state_ready_)
        seed_references();
      command_claim_.store(change->claim);
      ecm_->Component<PhysicsClockComponent>(model_entity_)
          ->Data()
          .angular_velocity_active =
          active_ && change->claim.mode == CommandMode::AngularVelocity;
    }
    return ReturnType::OK;
  }

  void invalidate_calibration() {
    calibrated_ = false;
    angle_zero_.fill(0);
    angular_valid_.fill(0);
    valid_angles_.store(0);
  }

  void read_calibration(const kin::Coordinates &q,
                        const kin::Coordinates &qdot) {
    const auto claim = command_claim_.load();
    if (claim.calibration && claim.calibration == enabled_motors_) {
      kin::Coordinates zeros{};
      bool complete = true;
      for (std::size_t axis = 0; axis < ActuatorCount; ++axis) {
        if (!(enabled_motors_ & (1u << PublicForAxis[axis])))
          continue;
        const auto midpoint = calibration_midpoint_[axis];
        const auto half = calibration_half_travel_[axis];
        const auto zero =
            reference_mapping_.neutral_from_stroke(axis, midpoint, q[axis]);
        complete &= std::isfinite(midpoint) && std::isfinite(half) &&
                    half > 0 && bool(zero);
        zeros[axis] = zero.position;
      }
      if (complete) {
        angle_zero_ = zeros;
        calibrated_ = true;
      } else {
        invalidate_calibration();
      }
    }

    const auto pitch_limits = [&](std::size_t angle, std::size_t axis,
                                  double mechanism_sign) {
      const bool positive = measured_jacobian_[axis] * mechanism_sign > 0;
      angular_reverse_[angle] =
          positive ? limit_switch_lower_[axis] : limit_switch_upper_[axis];
      angular_forward_[angle] =
          positive ? limit_switch_upper_[axis] : limit_switch_lower_[axis];
    };
    pitch_limits(Backboard, kin::FramePitch, 1.);
    pitch_limits(FootPlate, kin::FootPitch, kin::kFootPitchMechanismSign);
    angular_reverse_[Ml] = limit_switch_upper_[kin::TorsoLateral] ||
                           limit_switch_upper_[kin::HipLateral];
    angular_forward_[Ml] = limit_switch_lower_[kin::TorsoLateral] ||
                           limit_switch_lower_[kin::HipLateral];

    kin::MlState ml;
    if (calibrated_ && reference_mapping_.observe_ml(q, qdot, angle_zero_,
                                                     ml) != kin::Error::None)
      invalidate_calibration();
    angular_position_ = {q[kin::FramePitch] - angle_zero_[kin::FramePitch],
                         kin::kFootPitchMechanismSign *
                             (q[kin::FootPitch] - angle_zero_[kin::FootPitch]),
                         calibrated_ ? ml.position : position_[Ml]};
    angular_velocity_ = {qdot[kin::FramePitch],
                         kin::kFootPitchMechanismSign * qdot[kin::FootPitch],
                         calibrated_ ? ml.velocity : velocity_[Ml]};
    const unsigned valid = calibrated_ ? enabled_angles_ : 0;
    ml_separation_limit_ =
        calibrated_ && std::abs(ml.separation_m) >= ml_max_separation_m_;
    for (std::size_t angle = 0; angle < AngularCount; ++angle)
      angular_valid_[angle] = (valid & (1u << angle)) != 0;
    valid_angles_.store(valid);
  }

  hardware_interface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &) override {
    active_ = true;
    references_seeded_ = false;
    if (state_ready_)
      seed_references();
    ecm_->Component<PhysicsClockComponent>(model_entity_)
        ->Data()
        .angular_velocity_active =
        command_claim_.load().mode == CommandMode::AngularVelocity;
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  hardware_interface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &) override {
    active_ = false;
    invalidate_calibration();
    ecm_->Component<PhysicsClockComponent>(model_entity_)
        ->Data()
        .angular_velocity_active = false;
    zero_drive_efforts();
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  ReturnType read(const rclcpp::Time &, const rclcpp::Duration &) override {
    const rclcpp::Time now(physics_clock().time_ns, RCL_ROS_TIME);
    if (now.seconds() < read_time_s_) {
      calibration_midpoint_.fill(NAN);
      invalidate_calibration();
    }
    read_time_s_ = now.seconds();
    const auto mask = digital_mask_.load(std::memory_order_relaxed);
    for (std::size_t i = 0; i < digital_inputs_.size(); ++i)
      digital_inputs_[i] = (mask >> i) & 1u;
    for (std::size_t i = 0; i < force_plates_.size(); ++i)
      force_plates_[i]->read(now.nanoseconds(), force_plate_timeouts_[i]);
    try {
      kin::Coordinates q{}, qdot{};
      for (std::size_t axis = 0; axis < ActuatorCount; ++axis) {
        q[axis] = joint_state(PhysicalForAxis[axis]);
        qdot[axis] = joint_state(PhysicalForAxis[axis], true);
      }
      // observe() fills all seven states, including s=f(q), sdot=J*qdot for
      // the two virtual pitch actuators and the signed lateral strokes.
      if (reference_mapping_.observe(q, qdot, position_, velocity_,
                                     measured_jacobian_) != kin::Error::None)
        throw std::runtime_error("Invalid measured actuator/ML state");
      // Publish switches only in read(): the wrapper then updates controllers
      // before the next write can enforce them. Include contact overshoot and
      // mapping roundoff rather than requiring exact floating-point equality.
      constexpr double switch_tolerance = 1e-10; // metres
      for (std::size_t axis = 0; axis < ActuatorCount; ++axis) {
        const auto joint = PublicForAxis[axis];
        limit_switch_lower_[axis] =
            position_[joint] <= position_lower_limits_[joint] +
                                    limit_switch_offsets_[axis] + switch_tolerance;
        limit_switch_upper_[axis] =
            position_[joint] >= position_upper_limits_[joint] -
                                    limit_switch_offsets_[axis] - switch_tolerance;
      }
      read_calibration(q, qdot);
      physical_position_ = q;
      physical_velocity_ = qdot;
      effort_[Backboard] = drive_effort_[BackboardJoint];
      effort_[FootPlate] =
          kin::kFootPitchMechanismSign * drive_effort_[FootPlateJoint];
      effort_[Ml] = reference_mapping_.ml_gain() *
                    (drive_effort_[TorsoJoint] + drive_effort_[HipJoint]);
      // Virtual work: tau_q = J * F_actuator. These are commanded equivalent
      // efforts, NOT measured motor forces or reconstructed linkage reactions.
      for (std::size_t axis = 0; axis < ActuatorCount; ++axis)
        effort_[PublicForAxis[axis]] =
            drive_effort_[PhysicalForAxis[axis]] / measured_jacobian_[axis];
      if (last_state_publish_ns_ < 0 ||
          now.nanoseconds() - last_state_publish_ns_ >=
              1e9 / physical_state_rate_hz_) {
        physical_msg_.header.stamp = now;
        for (size_t axis_index = 0; axis_index < physical_count_;
             ++axis_index) {
          physical_msg_.position[axis_index] = joint_state(axis_index);
          physical_msg_.velocity[axis_index] = joint_state(axis_index, true);
        }
        physical_msg_.position[physical_count_] = position_[Ml];
        physical_msg_.velocity[physical_count_] = velocity_[Ml];
        state_pub_->publish(physical_msg_);
        last_state_publish_ns_ = now.nanoseconds();
      }
      feedback_valid_ = 1;
      state_ready_ = true;
    } catch (const std::exception &ex) {
      feedback_valid_ = 0;
      calibration_midpoint_.fill(NAN);
      invalidate_calibration();
      if (state_ready_) {
        // Empty components are tolerated only until the first successful
        // read.
        RCLCPP_ERROR(nh_->get_logger(), "RISER read: %s", ex.what());
        zero_drive_efforts();
        return ReturnType::ERROR;
      }
      return ReturnType::OK;
    }
    return ReturnType::OK;
  }
  ReturnType write(const rclcpp::Time &, const rclcpp::Duration &) override {
    // The resource manager may replace callback time with a delayed ROS clock.
    // Physics context is supplied synchronously by our Gazebo plugin instead.
    const auto &clock = physics_clock();
    if (clock.paused || clock.step_ns <= 0)
      return ReturnType::OK;
    const auto write_time_ns = clock.time_ns;
    if (last_write_ns_ >= 0 && write_time_ns < last_write_ns_) {
      previous_pitch_velocity_valid_ = false;
      references_seeded_ = false;
      calibration_midpoint_.fill(NAN);
      invalidate_calibration();
    }
    const double step_seconds = clock.step_ns * 1e-9;
    last_write_ns_ = write_time_ns;
    if (!state_ready_ || feedback_valid_ != 1) {
      zero_drive_efforts();
      return ReturnType::OK;
    }
    if (!active_) {
      // Disable servo effort but retain the removed bodies' passive dynamics.
      zero_drive_efforts();
      try {
        if (step_seconds > 0)
          apply_pitch_efforts(step_seconds); // applies joint efforts.
      } catch (const std::exception &ex) {
        RCLCPP_ERROR(nh_->get_logger(), "RISER passive dynamics: %s",
                     ex.what());
        return ReturnType::ERROR;
      }
      return ReturnType::OK;
    }
    try {
      if (step_seconds <= 0)
        return ReturnType::OK;
      if (!references_seeded_)
        seed_references();
      const auto claim = command_claim_.load();
      if (!kin::angles_ready(claim, valid_angles_.load())) {
        zero_drive_efforts();
        return ReturnType::ERROR;
      }
      if (claim.mode != CommandMode::None)
        update_references(claim, step_seconds);

      // 2. Pitch servos consume independent angular targets. Actuator modes
      // supplied these through the nonlinear inverse; reduced physics is
      // intact.
      for (const auto axis : {kin::FramePitch, kin::FootPitch}) {
        const auto joint = PhysicalForAxis[axis];
        drive_effort_[joint] =
            pitch_kp_[joint] *
                (physical_reference_position_[axis] - joint_state(joint)) +
            pitch_kd_[joint] *
                (physical_reference_velocity_[axis] - joint_state(joint, true));
      }
      // 3. Slide servos always consume PHYSICAL slide coordinates, not strokes.
      // Angular mode expands ML; actuator mode preserves each independent slide
      // and the canonical stroke sign (currently both lateral ratios are -1).
      for (const auto axis : {kin::TorsoLateral, kin::HipLateral}) {
        const auto joint = PhysicalForAxis[axis];
        drive_effort_[joint] =
            lateral_kp_ *
                (physical_reference_position_[axis] - joint_state(joint)) +
            lateral_kd_ *
                (physical_reference_velocity_[axis] - joint_state(joint, true));
      }
      // 4. Limit actuator effort, add reduced pitch dynamics, then write all
      // four physical commands to the entity-component manager for physics.
      for (size_t axis_index = 0; axis_index < 4; ++axis_index) {
        const double limit = axis_index < 2 ? pitch_torque_limits_[axis_index]
                                            : lateral_force_limit_;
        drive_effort_[axis_index] =
            std::clamp(drive_effort_[axis_index], -limit, limit);
      }
      apply_pitch_efforts(step_seconds);
      set_joint_effort(2, drive_effort_[2]);
      set_joint_effort(3, drive_effort_[3]);
    } catch (const std::exception &ex) {
      zero_drive_efforts();
      RCLCPP_ERROR(nh_->get_logger(), "RISER write: %s", ex.what());
      return ReturnType::ERROR;
    }
    return ReturnType::OK;
  }
};
} // namespace riser_gazebo
PLUGINLIB_EXPORT_CLASS(riser_gazebo::AngularSystem,
                       gz_ros2_control::GazeboSimSystemInterface)
