#include "riser_inverted_pendulum/inverted_pendulum_logic.hpp"

int main() {
  using namespace riser_inverted_pendulum_controller;
  logic::InvertedPendulumLogic model;
  constexpr double test_rate_limit = 0.02;
  logic::Parameters parameters;
  parameters.max_rate_rad_s = test_rate_limit;
  logic::Configuration settings;
  parameters.mass = 0.;
  if (!logic::InvertedPendulumLogic::prepare(parameters, settings))
    return 1;
  parameters.mass = 70.;
  parameters.lower_pendulum_angle_rad = -.12;
  parameters.upper_pendulum_angle_rad = .12;
  parameters.hard_lower_angle_rad = -.16;
  parameters.hard_upper_angle_rad = .19;
  if (logic::InvertedPendulumLogic::prepare(parameters, settings))
    return 1;
  model.apply(settings, test_rate_limit);
  if (model.activate())
    return 1;

  logic::Inputs inputs{};
  inputs.ankle_wrench = {30., 0., 1., true};
  if (model.update(inputs, 1., 0.001).velocity_command != 0. ||
      !model.set_state(logic::PENDULUM_ACTIVE))
    return 1;
  const auto first = model.update(inputs, 1., 0.001);
  const auto second = model.update(inputs, 1.002, 0.002);
  const double rate = first.velocity_command;
  if (first.error || second.error || rate <= 0. ||
      std::abs(second.velocity_command - 3. * rate) > 1e-12)
    return 1;

  if (model.update(inputs, 1.1, 0.1).velocity_command != test_rate_limit)
    return 1;
  inputs.ankle_wrench.T_x = -30.;
  if (model.update(inputs, 1.101, 0.001).velocity_command >= test_rate_limit)
    return 1;

  model.deactivate();
  if (model.activate() || !model.set_state(logic::PENDULUM_ACTIVE))
    return 1;
  inputs.ankle_wrench.T_x = 0.;
  if (model.update(inputs, 2., 0.001).velocity_command != 0.)
    return 1;
  inputs.angle.position = parameters.upper_pendulum_angle_rad;
  const auto at_soft_limit = model.update(inputs, 2.001, 0.001);
  if (at_soft_limit.error || std::abs(at_soft_limit.velocity_command) > test_rate_limit)
    return 1;
  inputs.forward_limit = true;
  const auto stopped = model.update(inputs, 2.002, 0.001);
  if (stopped.error || stopped.velocity_command != 0.)
    return 1;

  for (const double side : {-1., 1.}) {
    model.deactivate();
    if (model.set_state(logic::RETURN_TO_VERTICAL) ||
        model.set_state(logic::PENDULUM_ACTIVE) || model.activate() ||
        !model.set_state(logic::PENDULUM_ACTIVE))
      return 2;
    inputs.forward_limit = false;
    inputs.angle = {side * .06, side * test_rate_limit};
    inputs.ankle_wrench.T_x = side * 40.;
    const auto outward = model.update(inputs, 3., .1);
    if (outward.error || side * outward.velocity_command != test_rate_limit ||
        !model.set_state(logic::RETURN_TO_VERTICAL) ||
        model.set_state(logic::RETURN_TO_VERTICAL) ||
        model.set_state(logic::PENDULUM_ACTIVE))
      return 2;
    const auto braking = model.update(inputs, 3.01, .01);
    if (braking.error || side * braking.velocity_command <= 0. ||
        side * braking.velocity_command >= test_rate_limit)
      return 3;
    const double hard_angle = side < 0. ? parameters.hard_lower_angle_rad
                                        : parameters.hard_upper_angle_rad;
    inputs.angle.position = hard_angle - side * .001;
    const auto near_limit = model.update(inputs, 3.02, .01);
    if (near_limit.error || side * near_limit.velocity_command <= 0. ||
        std::abs(near_limit.velocity_command) > .001)
      return 3;
    inputs.angle.position = hard_angle;
    if (model.update(inputs, 3.03, .01).velocity_command != 0.)
      return 3;

    inputs.angle = {side * .04, 0.};
    const auto returning = model.update(inputs, 3.28, .25);
    if (returning.error ||
        std::abs(returning.velocity_command + side * test_rate_limit / 2.) > 1e-12)
      return 4;
    inputs.angle.position = side * .005;
    const auto approach = model.update(inputs, 3.53, .25);
    if (approach.error ||
        std::abs(approach.velocity_command + side * test_rate_limit / 2.) > 1e-12)
      return 4;
    inputs.angle = {0., 0.};
    if (model.update(inputs, 3.54, .01).velocity_command != 0. ||
        model.update(inputs, 3.55, .01).velocity_command != 0. ||
        !model.set_state(logic::PENDULUM_ACTIVE) ||
        side * model.update(inputs, 3.56, .01).velocity_command <= 0.)
      return 4;
  }
}
