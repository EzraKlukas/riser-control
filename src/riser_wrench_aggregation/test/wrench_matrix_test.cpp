#include "riser_wrench_aggregation/wrench_aggregation_controller.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  using namespace riser_wrench_aggregation;
  using Callback = controller_interface::CallbackReturn;
  using Result = controller_interface::return_type;

  std::array<double, PlateInterfaceNames.size()> values{0., 0., 0., 2., 3., 0., 1.};
  std::vector<std::shared_ptr<hardware_interface::StateInterface>> storage;
  WrenchAggregationController controller;
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "wrench_matrix_test";
  params.controller_manager_update_rate = 1000;
  params.node_options = controller.define_custom_node_options();
  params.node_options.parameter_overrides({
      rclcpp::Parameter("right_plate_enabled", false),
      rclcpp::Parameter("fixed_flat_footplate", true),
  });
  const rclcpp_lifecycle::State lifecycle;
  if (controller.init(params) != Result::OK ||
      controller.on_configure(lifecycle) != Callback::SUCCESS)
    return 1;
  std::vector<hardware_interface::LoanedStateInterface> states;
  for (std::size_t i = 0; i < values.size(); ++i) {
    storage.push_back(std::make_shared<hardware_interface::StateInterface>(
        "left_force_plate", PlateInterfaceNames[i], &values[i]));
    states.emplace_back(storage.back());
  }
  controller.assign_interfaces({}, std::move(states));
  const auto outputs = controller.on_export_state_interfaces_list();
  const auto torque_x = [&] { return outputs[3]->get_optional().value_or(NAN); };
  std::int64_t stamp_ns = 1000000000;
  const auto tick = [&] {
    return controller.update_and_write_commands(
        rclcpp::Time(stamp_ns), rclcpp::Duration::from_seconds(.001));
  };
  if (controller.on_activate(lifecycle) != Callback::SUCCESS ||
      tick() != Result::OK || torque_x() != 2.)
    return 2;

  const auto node = controller.get_node();
  const std::vector<double> swap_xy{0., 1., 0., 1., 0., 0., 0., 0., 1.};
  if (!node->set_parameter(
          rclcpp::Parameter("symmetric_wrench_transformation", swap_xy)).successful ||
      torque_x() != 2. || tick() != Result::OK || torque_x() != 3.)
    return 3;
  const std::vector<double> reverse_x{-1., 0., 0., 0., 1., 0., 0., 0., 1.};
  if (!node->set_parameters_atomically({
          rclcpp::Parameter("left_wrench_transformation", reverse_x),
          rclcpp::Parameter("same_transformation", false),
      }).successful || tick() != Result::OK || torque_x() != -2.)
    return 4;
  for (const auto &invalid : {std::vector<double>{1.}, std::vector<double>(9, NAN)}) {
    if (node->set_parameters_atomically({
            rclcpp::Parameter("left_wrench_transformation", invalid),
            rclcpp::Parameter("matrix_transformation", false),
        }).successful || tick() != Result::OK || torque_x() != -2.)
      return 5;
  }
  if (!node->set_parameter(rclcpp::Parameter("matrix_transformation", false)).successful ||
      tick() != Result::OK || torque_x() != 2.)
    return 6;

  if (!node->set_parameters_atomically({
          rclcpp::Parameter("left_wrench_gain", 3.),
          rclcpp::Parameter("right_wrench_gain", 4.),
          rclcpp::Parameter("same_scaling", false),
      }).successful || torque_x() != 2. || tick() != Result::OK || torque_x() != 6.)
    return 7;
  if (!node->set_parameters_atomically({
          rclcpp::Parameter("ankle_wrench_gain", 2.),
          rclcpp::Parameter("same_scaling", true),
          rclcpp::Parameter("custom_transformation", false),
      }).successful || tick() != Result::OK || torque_x() != 4.)
    return 7;
  values[1] = 1.;
  if (!node->set_parameters_atomically({
          rclcpp::Parameter("scaling", false),
          rclcpp::Parameter("ankle_to_left_plate_origin", std::vector<double>{0., 0., 1.}),
          rclcpp::Parameter("ankle_to_right_plate_origin", std::vector<double>{0., 0., 1.}),
      }).successful || tick() != Result::OK || torque_x() != 1.)
    return 8;
  values[1] = 0.;
  for (const auto &hardware : {
           rclcpp::Parameter("right_plate_enabled", true),
           rclcpp::Parameter("fixed_flat_footplate", false),
           rclcpp::Parameter("read_time_interface", "other/read_time")}) {
    if (node->set_parameter(hardware).successful)
      return 8;
  }

  if (argc != 2 ||
      !node->set_parameters_atomically({
          rclcpp::Parameter("perturbation.csv_path", argv[1]),
          rclcpp::Parameter("perturbation.csv_sample_period_s", .25),
          rclcpp::Parameter("perturbation.multisine_peak_nm", 5.),
          rclcpp::Parameter("perturbation.multisine_low_hz", .3),
          rclcpp::Parameter("perturbation.multisine_high_hz", 3.),
      }).successful || tick() != Result::OK ||
      node->set_parameter(rclcpp::Parameter("perturbation.multisine_high_hz", .1)).successful ||
      node->set_parameter(rclcpp::Parameter("perturbation.csv_path", std::string(argv[1]) + ".missing")).successful)
    return 9;
  auto client_node = std::make_shared<rclcpp::Node>("wrench_matrix_test_client");
  auto play = client_node->create_client<std_srvs::srv::Trigger>(
      "/wrench_matrix_test/play_perturbation");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(client_node);
  executor.add_node(node->get_node_base_interface());
  const auto start_csv = [&] {
    if (!play->wait_for_service(std::chrono::seconds(2)))
      return false;
    auto request = play->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>());
    return executor.spin_until_future_complete(request, std::chrono::seconds(2)) ==
               rclcpp::FutureReturnCode::SUCCESS &&
           request.get()->success;
  };
  if (!start_csv() || tick() != Result::OK || torque_x() != 2.)
    return 10;
  stamp_ns += 125000000;
  if (tick() != Result::OK || torque_x() != 6. ||
      !node->set_parameter(rclcpp::Parameter("ankle_wrench_gain", 3.)).successful)
    return 10;
  stamp_ns += 125000000;
  if (tick() != Result::OK || torque_x() != 10. ||
      !node->set_parameter(rclcpp::Parameter("perturbation.csv_sample_period_s", .5)).successful ||
      tick() != Result::OK || torque_x() != 2. || !start_csv())
    return 10;
  const auto sample_time = [&] { return outputs[6]->get_optional().value_or(NAN); };
  const auto valid = [&] { return outputs[7]->get_optional().value_or(NAN); };
  const auto miss_five = [&] {
    const double previous_torque = torque_x();
    const double previous_time = sample_time();
    values.back() = 0.;
    for (int cycle = 0; cycle < 5; ++cycle) {
      stamp_ns += 1000000;
      if (tick() != Result::OK || valid() != 1. ||
          torque_x() != previous_torque || sample_time() != previous_time)
        return false;
    }
    return true;
  };
  if (!miss_five())
    return 11;
  values.back() = 1.;
  values[3] = 7.;
  stamp_ns += 1000000;
  if (tick() != Result::OK || valid() != 1. || torque_x() != 7. ||
      sample_time() != rclcpp::Time(stamp_ns).seconds() || !miss_five())
    return 12;
  stamp_ns += 1000000;
  if (tick() != Result::ERROR || valid() != 0. || !std::isnan(torque_x()))
    return 13;
  if (controller.on_deactivate(lifecycle) != Callback::SUCCESS ||
      controller.on_activate(lifecycle) != Callback::SUCCESS)
    return 14;
  for (int cycle = 0; cycle < 6; ++cycle) {
    stamp_ns += 1000000;
    if (tick() != Result::OK || valid() != 0. || !std::isnan(torque_x()))
      return 14;
  }
  values.back() = 1.;
  if (tick() != Result::OK || valid() != 1. || torque_x() != 7.)
    return 14;
  controller.on_deactivate(lifecycle);
  controller.release_interfaces();
  rclcpp::shutdown();
}
