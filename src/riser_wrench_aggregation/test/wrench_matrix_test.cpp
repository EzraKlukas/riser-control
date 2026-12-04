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
  const auto tick = [&] {
    return controller.update_and_write_commands(
        rclcpp::Time(1000000000), rclcpp::Duration::from_seconds(.001));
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
      tick() != Result::OK || torque_x() != 2. ||
      node->set_parameter(rclcpp::Parameter("ankle_wrench_gain", 2.)).successful)
    return 6;
  controller.on_deactivate(lifecycle);
  controller.release_interfaces();
  rclcpp::shutdown();
}
