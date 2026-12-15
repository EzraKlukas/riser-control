#include <rclcpp/rclcpp.hpp>
#include <riser_inverted_pendulum/inverted_pendulum_controller.hpp>

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  using namespace riser_inverted_pendulum_controller;
  using Callback = controller_interface::CallbackReturn;
  using Result = controller_interface::return_type;
  std::shared_ptr<hardware_interface::CommandInterface> command;
  std::vector<std::shared_ptr<hardware_interface::StateInterface>> storage;
  InvertedPendulumController controller;
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "balance_mode_test";
  params.controller_manager_update_rate = 1000;
  params.node_options = controller.define_custom_node_options();
  params.node_options.parameter_overrides({
      rclcpp::Parameter("lower_pendulum_angle_rad", -.06),
      rclcpp::Parameter("upper_pendulum_angle_rad", .06),
      rclcpp::Parameter("hard_lower_angle_rad", -.20),
      rclcpp::Parameter("hard_upper_angle_rad", .21),
      rclcpp::Parameter("time_torque_damping_s", 0.),
  });
  params.robot_description = R"(<robot name="balance_test">
    <link name="base"/><link name="board"/>
    <joint name="foot_plate_pitch" type="continuous"><parent link="base"/><child link="board"/></joint>
    <link name="backboard"/>
    <joint name="backboard_pitch" type="continuous"><parent link="base"/><child link="backboard"/></joint>
    <link name="lateral"/>
    <joint name="ml_angle" type="continuous"><parent link="base"/><child link="lateral"/></joint>
    <ros2_control name="balance" type="system"><hardware><plugin>mock_components/GenericSystem</plugin></hardware>
    <joint name="foot_plate_pitch"><param name="velocity_limit">0.1</param><state_interface name="valid"/><state_interface name="reverse_limit"/><state_interface name="forward_limit"/>
    <command_interface name="velocity"/><state_interface name="position"/><state_interface name="velocity"/>
    </joint>
    <joint name="backboard_pitch"><param name="velocity_limit">0.012</param>
    <command_interface name="velocity"/><state_interface name="position"/><state_interface name="velocity"/>
    <state_interface name="valid"/><state_interface name="reverse_limit"/><state_interface name="forward_limit"/>
    </joint>
    <joint name="ml_angle"><param name="velocity_limit">0.05</param>
    <command_interface name="velocity"/><state_interface name="position"/><state_interface name="velocity"/>
    <state_interface name="valid"/><state_interface name="reverse_limit"/><state_interface name="forward_limit"/>
    <state_interface name="separation_limit"/>
    </joint>
    <sensor name="digital_inputs"><state_interface name="button_1"/>
     <state_interface name="button_2"/><state_interface name="button_3"/>
     <state_interface name="button_4"/></sensor>
    </ros2_control></robot>)";
  if (controller.init(params) != Result::OK)
    return 1;
  const rclcpp_lifecycle::State lifecycle;
  for (const auto *mode : {"backboard", "footplate"}) {
    controller.get_node()->set_parameter(rclcpp::Parameter("mode", mode));
    if (controller.on_configure(lifecycle) != Callback::SUCCESS)
      return 2;
  }
  const auto needed = controller.state_interface_configuration().names;
  const std::vector<std::string> commands_needed{"foot_plate_pitch/velocity"};
  if (controller.command_interface_configuration().names != commands_needed ||
      needed.size() != 13 ||
      std::vector<std::string>(needed.end() - 4, needed.end()) !=
          std::vector<std::string>{"digital_inputs/button_1", "digital_inputs/button_2",
                                   "digital_inputs/button_3", "digital_inputs/button_4"})
    return 3;
  double rate = NAN;
  double separation_limit = 0.;
  // A positive physical ankle torque projects to negative toes-up torque.
  // At zero mechanism angle it produces a negative mechanism rate.
  constexpr std::size_t TorqueY = 12;
  std::array<double, 13> values{0., 0., 0., 0., 0., 2., 1., 1.};
  values[TorqueY] = -2.;
  const std::array<std::string, 13> names{
      "foot_plate_pitch/position", "foot_plate_pitch/velocity",
      "foot_plate_pitch/valid", "foot_plate_pitch/reverse_limit", "foot_plate_pitch/forward_limit",
      "ankle_wrench/torque.x",    "ankle_wrench/sample_time",
      "ankle_wrench/valid",
      "digital_inputs/button_1", "digital_inputs/button_2",
      "digital_inputs/button_3", "digital_inputs/button_4", "ankle_wrench/torque.y"};
  const auto assign = [&](const std::string &joint) {
    command = std::make_shared<hardware_interface::CommandInterface>(
        joint, "velocity", &rate);
    storage.clear();
    std::vector<hardware_interface::LoanedCommandInterface> commands;
    commands.emplace_back(command, nullptr);
    std::vector<hardware_interface::LoanedStateInterface> states;
    for (size_t i = 0; i < names.size(); ++i) {
      const auto slash = names[i].find('/');
      const auto resource = names[i].substr(0, slash);
      storage.push_back(std::make_shared<hardware_interface::StateInterface>(
          resource == "foot_plate_pitch" ? joint : resource,
          names[i].substr(slash + 1), &values[i]));
    }
    if (joint == "ml_angle")
      storage.push_back(std::make_shared<hardware_interface::StateInterface>(
          joint, "separation_limit", &separation_limit));
    for (const auto &state : storage)
      states.emplace_back(state);
    controller.assign_interfaces(std::move(commands), std::move(states));
  };
  assign("foot_plate_pitch");
  if (controller.on_activate(lifecycle) != Callback::FAILURE)
    return 4;
  values[2] = 1;
  const auto set_mass = [&](double mass) {
    return controller.get_node()->set_parameter(rclcpp::Parameter("mass", mass)).successful;
  };
  if (set_mass(-1.) || !set_mass(70.))
    return 4;
  const auto node = controller.get_node();
  auto client_node = std::make_shared<rclcpp::Node>("return_test_client");
  auto start = client_node->create_client<std_srvs::srv::Trigger>(
      "/balance_mode_test/activate_pendulum");
  auto start_buttons = client_node->create_client<std_srvs::srv::Trigger>(
      "/balance_mode_test/activate_buttons");
  auto recenter = client_node->create_client<std_srvs::srv::Trigger>(
      "/balance_mode_test/return_to_home");
  auto start_cosine = client_node->create_client<std_srvs::srv::Trigger>(
      "/balance_mode_test/activate_cosine_stability");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(client_node);
  executor.add_node(node->get_node_base_interface());
  const auto trigger = [&](const auto &client) {
    if (!client->wait_for_service(std::chrono::seconds(2)))
      return false;
    auto request = client->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>());
    return executor.spin_until_future_complete(request, std::chrono::seconds(2)) ==
               rclcpp::FutureReturnCode::SUCCESS && request.get()->success;
  };
  const auto tick = [&] {
    return controller.update(rclcpp::Time(1001000000),
                             rclcpp::Duration::from_seconds(.001));
  };
  const auto set_feed_forward = [&](bool enabled) {
    return node->set_parameter(rclcpp::Parameter("feed_forward", enabled)).successful;
  };
  if (trigger(start_cosine) ||
      controller.on_activate(lifecycle) != Callback::SUCCESS ||
      tick() != Result::OK || rate != 0.)
    return 19;
  values[5] = 0.;
  if (!set_feed_forward(true) || !trigger(start) || set_feed_forward(false) ||
      tick() != Result::OK || !trigger(recenter) || tick() != Result::OK ||
      !set_feed_forward(false))
    return 22;
  if (!trigger(start_cosine) || trigger(start_cosine) ||
      set_feed_forward(true) || tick() != Result::OK || rate != 0. ||
      node->set_parameter(rclcpp::Parameter("cosine_stability_center_rad", NAN))
          .successful ||
      node->set_parameter(rclcpp::Parameter("cosine_stability_half_width_rad", 0.))
          .successful ||
      !node->set_parameters_atomically({
          rclcpp::Parameter("cosine_stability_center_rad", .002),
          rclcpp::Parameter("cosine_stability_half_width_rad", .01),
          rclcpp::Parameter("cosine_stability_strength_rad", .003)}).successful ||
      tick() != Result::OK || rate >= 0.)
    return 19;
  const double cosine_rate = rate;
  if (!node->set_parameter(rclcpp::Parameter("gravity", 0.)).successful ||
      !trigger(start) || tick() != Result::OK || rate != cosine_rate ||
      !node->set_parameter(rclcpp::Parameter("gravity", 9.81)).successful ||
      !trigger(recenter) || trigger(start_cosine) || tick() != Result::OK ||
      rate != 0.)
    return 19;
  values[5] = 2.;
  const double initial_acceleration =
      node->get_parameter("max_acceleration_rad_s2").as_double();
  const auto set_acceleration = [&](double limit) {
    return node->set_parameter(rclcpp::Parameter("max_acceleration_rad_s2", limit))
        .successful;
  };
  if (set_acceleration(-1.) || set_acceleration(NAN) ||
      !set_acceleration(.01) || !trigger(start) || tick() != Result::OK ||
      std::abs(rate + .00001) > 1e-12)
    return 20;
  values[5] = -2.;
  if (tick() != Result::OK || std::abs(rate) > 1e-12 ||
      !set_acceleration(initial_acceleration))
    return 20;
  values[5] = 2.;
  if (tick() != Result::OK || rate >= -.00001)
    return 4;
  if (!set_mass(75.) || set_mass(0.) ||
      controller.get_node()->set_parameter(rclcpp::Parameter("mode", "ml")).successful)
    return 5;

  values[0] = 0.03;
  values[5] = 0.;
  const double previous_rate = rate;
  if (tick() != Result::OK || rate <= previous_rate)
    return 6;

  if (node->set_parameters_atomically({rclcpp::Parameter("gravity", 0.),
                                      rclcpp::Parameter("height", -1.)}).successful ||
      node->get_parameter("gravity").as_double() != 9.81)
    return 7;
  values[1] = 0.01;
  const double inertia = 0.35 * 75. * 1.8 * 1.8;
  // Clear command history before checking each measured-state contribution.
  const auto restart_balance = [&] {
    return controller.on_deactivate(lifecycle) == Callback::SUCCESS &&
           controller.on_activate(lifecycle) == Callback::SUCCESS &&
           trigger(start);
  };
  const double expected_rate = -2. * values[1] * .001 / inertia;
  if (!restart_balance() ||
      !node->set_parameters_atomically({rclcpp::Parameter("gravity", 0.),
                                       rclcpp::Parameter("height", 1.8),
                                       rclcpp::Parameter("viscosity", 2.)}).successful ||
      tick() != Result::OK || std::abs(rate - expected_rate) > 1e-12)
    return 8;

  const double signed_torque =
      .971 * 75. * (-9.81) * (.56 * 1.8) * values[0] + 2. * values[1];
  const double signed_rate = signed_torque * .001 / inertia;
  if (!restart_balance() ||
      !node->set_parameters_atomically({rclcpp::Parameter("gravity", -9.81),
                                       rclcpp::Parameter("viscosity", -2.)}).successful ||
      tick() != Result::OK || std::abs(rate - signed_rate) > 1e-12 ||
      node->set_parameter(rclcpp::Parameter("gravity", NAN)).successful ||
      node->set_parameter(rclcpp::Parameter("viscosity", NAN)).successful ||
      !node->set_parameters_atomically({rclcpp::Parameter("gravity", 0.),
                                       rclcpp::Parameter("viscosity", 2.)}).successful)
    return 21;

  if (!node->set_parameter(rclcpp::Parameter("max_rate_rad_s", 1e-6)).successful ||
      tick() != Result::OK || std::abs(rate) != 1e-6)
    return 9;
  if (node->get_parameter("hard_lower_angle_rad").as_double() != -.20 ||
      node->get_parameter("hard_upper_angle_rad").as_double() != .21 ||
      node->set_parameter(rclcpp::Parameter("hard_lower_angle_rad", -.17)).successful ||
      node->set_parameter(rclcpp::Parameter("hard_upper_angle_rad", .17)).successful ||
      node->set_parameter(rclcpp::Parameter("upper_pendulum_angle_rad", .22)).successful)
    return 10;
  values[1] = 0.;
  if (!trigger(recenter) || tick() != Result::OK || rate >= 0. || trigger(start))
    return 10;
  values[0] = 0.;
  if (tick() != Result::OK || rate != 0. || !trigger(start))
    return 10;
  values[5] = 2.;
  if (tick() != Result::OK || rate >= 0.)
    return 10;
  const auto set_home = [&](double angle) {
    return node->set_parameter(rclcpp::Parameter("home_position_rad", angle))
        .successful;
  };
  values[0] = .03;
  if (set_home(.07) || set_home(NAN) || !set_home(.045) ||
      !trigger(recenter) || set_home(.02) || tick() != Result::OK ||
      rate <= 0. || set_home(.02) || trigger(start))
    return 17;
  values[0] = .045;
  if (tick() != Result::OK || rate != 0. || !set_home(.02) ||
      tick() != Result::OK || rate != 0. || !trigger(start) ||
      tick() != Result::OK || rate >= 0.)
    return 18;
  if (!set_home(.05))
    return 18;
  if (controller.on_deactivate(lifecycle) != Callback::SUCCESS)
    return 10;
  controller.release_interfaces();
  if (controller.on_cleanup(lifecycle) != Callback::SUCCESS ||
      !node->set_parameter(rclcpp::Parameter("mode", "ml")).successful ||
      controller.on_configure(lifecycle) != Callback::SUCCESS ||
      controller.command_interface_configuration().names !=
          std::vector<std::string>{"ml_angle/velocity"})
    return 11;
  assign("ml_angle");
  values[0] = .03;
  values[5] = -2.;
  values[TorqueY] = 2.;
  if (controller.state_interface_configuration().names.size() != 14 ||
      controller.on_activate(lifecycle) != Callback::SUCCESS ||
      !trigger(start))
    return 12;
  separation_limit = 1.;
  if (tick() != Result::OK || !(rate < 0.) || trigger(start))
    return 13;
  separation_limit = 0.;
  if (tick() != Result::OK || !(rate < 0.) || trigger(start))
    return 14;
  values[0] = 0.;
  if (tick() != Result::OK || rate != 0. || !trigger(start))
    return 15;
  if (node->set_parameter(rclcpp::Parameter("torque_delay_ms", 1001)).successful ||
      node->set_parameter(rclcpp::Parameter("torque_delay_ms", -1)).successful ||
      !node->set_parameter(rclcpp::Parameter("torque_delay_ms", 2)).successful)
    return 16;
  // Use opposite signs to catch a switch back to X on a live parameter update.
  values[5] = 2.;
  values[TorqueY] = -2.;
  values[6] = 1.002;
  if (tick() != Result::OK || rate <= 0. ||
      !node->set_parameter(rclcpp::Parameter("torque_delay_ms", 0)).successful ||
      tick() != Result::OK || rate >= 0.)
    return 16;
  values[TorqueY] = NAN;
  if (tick() != Result::ERROR || rate != 0.)
    return 16;
  values[TorqueY] = -2.;
  values[2] = 0.;
  if (tick() != Result::ERROR || rate != 0.)
    return 16;
  values[2] = 1.;
  if (controller.on_deactivate(lifecycle) != Callback::SUCCESS ||
      controller.on_activate(lifecycle) != Callback::SUCCESS)
    return 23;
  values[0] = .03;
  values[11] = 1.;
  if (!trigger(start_buttons) || tick() != Result::OK || rate != 0.)
    return 23;
  values[11] = 0.;
  for (int i = 0; i < 50; ++i)
    if (tick() != Result::OK || rate != 0.)
      return 23;
  values[8] = 1.;
  if (tick() != Result::OK || tick() != Result::OK || rate != 0.)
    return 23;
  values[11] = 1.;
  if (tick() != Result::OK || tick() != Result::OK || rate >= 0.)
    return 23;
  const double negative_rate = rate;
  if (node->set_parameter(rclcpp::Parameter("button_torque_gain", NAN)).successful ||
      !node->set_parameter(rclcpp::Parameter("button_torque_gain", -1.)).successful ||
      tick() != Result::OK || rate <= negative_rate)
    return 23;
  values[11] = 2.;
  if (tick() != Result::ERROR || rate != 0.)
    return 23;
  controller.on_deactivate(lifecycle);
  controller.release_interfaces();
  if (controller.on_cleanup(lifecycle) != Callback::SUCCESS ||
      !node->set_parameter(rclcpp::Parameter("mode", "backboard")).successful ||
      controller.on_configure(lifecycle) != Callback::SUCCESS ||
      controller.command_interface_configuration().names !=
          std::vector<std::string>{"backboard_pitch/velocity"})
    return 24;
  assign("backboard_pitch");
  values = {0., 0., 1., 0., 0., 2., 1., 1.};
  values[TorqueY] = -2.;
  if (controller.on_activate(lifecycle) != Callback::SUCCESS ||
      tick() != Result::OK || rate != 0. || !trigger(start) ||
      tick() != Result::OK || rate <= 0. || rate > .012)
    return 25;
  controller.on_deactivate(lifecycle);
  controller.release_interfaces();
  rclcpp::shutdown();
  return 0;
}
