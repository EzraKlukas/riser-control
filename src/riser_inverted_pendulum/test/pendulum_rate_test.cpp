#include "riser_inverted_pendulum/inverted_pendulum_logic.hpp"
#include <string_view>

int main() {
  using namespace riser_inverted_pendulum_controller;
  logic::InvertedPendulumLogic model;
  constexpr double test_rate_limit = 0.02;
  logic::Parameters parameters;
  parameters.max_rate_rad_s = test_rate_limit;
  parameters.time_torque_damping_s = 0.;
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
  settings.gravity = 0.;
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

  settings.gravity = parameters.gravity;
  model.apply(settings, test_rate_limit);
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
    const double home = side * .01;
    settings.home_position_rad = home;
    model.apply(settings, test_rate_limit);
    model.deactivate();
    if (model.set_state(logic::RETURN_TO_HOME) ||
        model.set_state(logic::PENDULUM_ACTIVE) || model.activate() ||
        !model.set_state(logic::PENDULUM_ACTIVE))
      return 2;
    inputs.forward_limit = false;
    inputs.angle = {side * .06, side * test_rate_limit};
    inputs.ankle_wrench.T_x = side * 40.;
    const auto outward = model.update(inputs, 3., .1);
    if (outward.error || side * outward.velocity_command != test_rate_limit ||
        !model.set_state(logic::RETURN_TO_HOME) ||
        model.set_state(logic::RETURN_TO_HOME) ||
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

    inputs.angle = {home + side * .04, 0.};
    const auto returning = model.update(inputs, 3.28, .25);
    if (returning.error ||
        std::abs(returning.velocity_command + side * test_rate_limit / 2.) > 1e-12)
      return 4;
    inputs.angle.position = home + side * .005;
    const auto approach = model.update(inputs, 3.53, .25);
    if (approach.error ||
        std::abs(approach.velocity_command + side * test_rate_limit / 2.) > 1e-12)
      return 4;
    inputs.angle = {home, 0.};
    if (model.update(inputs, 3.54, .01).velocity_command != 0. ||
        model.update(inputs, 3.55, .01).velocity_command != 0. ||
        !model.set_state(logic::PENDULUM_ACTIVE) ||
        side * model.update(inputs, 3.56, .01).velocity_command <= 0.)
      return 4;
  }

  logic::InvertedPendulumLogic delayed;
  parameters.gravity = 0.;
  parameters.max_rate_rad_s = 1.;
  parameters.torque_delay_ms = 1000;
  if (logic::InvertedPendulumLogic::prepare(parameters, settings))
    return 5;
  delayed.apply(settings, 1.);
  if (delayed.activate())
    return 5;
  inputs = {};
  const auto delay_tick = [&](double stamp, double torque) {
    inputs.ankle_wrench = {torque, 0., stamp, true};
    return delayed.update(inputs, stamp, .001);
  };
  constexpr double epoch = 1796333400.;
  // Fill more than the ring capacity while the controller holds position.
  for (int i = 0; i < 3000; ++i) {
    const double torque = i == 2000 ? settings.inertia : -settings.inertia;
    if (delay_tick(epoch + i * .001, torque).velocity_command != 0.)
      return 5;
  }
  if (!delayed.set_state(logic::PENDULUM_ACTIVE))
    return 5;
  const auto oldest_torque = delay_tick(epoch + 3., -settings.inertia);
  if (oldest_torque.error || std::abs(oldest_torque.velocity_command - .001) > 1e-12)
    return 5;
  settings.torque_delay_ms = 0;
  delayed.apply(settings, 1.);
  if (std::abs(delay_tick(epoch + 3.001, -settings.inertia).velocity_command) > 1e-12)
    return 5;
  delayed.deactivate();
  settings.torque_delay_ms = 1000;
  delayed.apply(settings, 1.);
  if (delayed.activate() || !delayed.set_state(logic::PENDULUM_ACTIVE))
    return 5;
  const auto warming_up = delay_tick(epoch + 3.002, settings.inertia);
  if (warming_up.error || warming_up.velocity_command != 0.)
    return 5;
  if (delay_tick(epoch + 4., -settings.inertia).velocity_command != 0. ||
      std::abs(delay_tick(epoch + 4.002, -settings.inertia).velocity_command -
               .001) > 1e-12)
    return 5;
  inputs.ankle_wrench.valid = false;
  if (!delayed.update(inputs, 5., .001).error)
    return 5;

  logic::InvertedPendulumLogic ramped;
  settings.time_torque_damping_s = .004;
  settings.torque_delay_ms = 0;
  ramped.apply(settings, 1.);
  if (ramped.activate() || !ramped.set_state(logic::PENDULUM_ACTIVE))
    return 6;
  inputs.ankle_wrench = {settings.inertia, 0., 5., true};
  double rate_before = 0.;
  for (const double gain : {0., .1464466094067262, .5, .8535533905932737, 1., 1.}) {
    const auto result = ramped.update(inputs, 5., .001);
    if (result.error ||
        std::abs(result.velocity_command - rate_before - gain * .001) > 1e-12)
      return 6;
    rate_before = result.velocity_command;
    if ((gain == 0. && !ramped.set_state(logic::COSINE_STABILITY)) ||
        (gain == .5 && !ramped.set_state(logic::PENDULUM_ACTIVE)))
      return 6;
  }
  if (!ramped.set_state(logic::RETURN_TO_HOME) ||
      ramped.update(inputs, 5., .001).velocity_command != 0. ||
      !ramped.set_state(logic::PENDULUM_ACTIVE) ||
      ramped.update(inputs, 5., .001).velocity_command != 0.)
    return 6;

  logic::Parameters cosine_parameters;
  cosine_parameters.cosine_stability_center_rad = .005;
  cosine_parameters.cosine_stability_half_width_rad = 0.;
  cosine_parameters.cosine_stability_strength_rad = .003;
  if (!logic::InvertedPendulumLogic::prepare(cosine_parameters, settings))
    return 7;
  cosine_parameters.cosine_stability_half_width_rad = .01;
  if (logic::InvertedPendulumLogic::prepare(cosine_parameters, settings))
    return 7;
  logic::InvertedPendulumLogic cosine;
  cosine.apply(settings, test_rate_limit);
  if (cosine.set_state(logic::COSINE_STABILITY))
    return 7;

  inputs = {};
  inputs.ankle_wrench = {0., 0., 6., true};
  const double gravity_step =
      .971 * settings.mass * settings.gravity * settings.com_height * .001 /
      settings.inertia;
  for (const double angle : {0., .005, .010, .015, .018}) {
    cosine.deactivate();
    if (cosine.activate() || !cosine.set_state(logic::COSINE_STABILITY))
      return 8;
    inputs.angle.position = angle;
    // Half the peak at the midpoint, twice the strength at the center.
    const double offset = angle == .005 ? .006 : (angle < .015 ? .003 : 0.);
    const auto result = cosine.update(inputs, 6., .001);
    const double expected = gravity_step * (angle - offset);
    if (result.error || std::abs(result.velocity_command - expected) > 1e-12)
      return 8;
  }

  inputs.angle = {};
  if (cosine.activate() || !cosine.set_state(logic::RETURN_TO_HOME) ||
      cosine.set_state(logic::COSINE_STABILITY) ||
      cosine.update(inputs, 6., .001).velocity_command != 0. ||
      !cosine.set_state(logic::COSINE_STABILITY))
    return 9;
  inputs.angle.position = .03;
  inputs.separation_limit = true;
  if (cosine.update(inputs, 6., .001).velocity_command >= 0. ||
      cosine.requested_state() != logic::RETURN_TO_NEUTRAL ||
      cosine.set_state(logic::COSINE_STABILITY))
    return 9;

  logic::InvertedPendulumLogic buttons;
  logic::Parameters invalid_button_parameters;
  invalid_button_parameters.button_torque_gain = logic::Unavailable;
  logic::Configuration unused_settings;
  if (!logic::InvertedPendulumLogic::prepare(invalid_button_parameters,
                                             unused_settings))
    return 22;
  settings.gravity = 0.;
  settings.lower_pendulum_angle_rad = -.12;
  settings.upper_pendulum_angle_rad = .12;
  buttons.apply(settings, 1.);
  if (buttons.activate() || buttons.set_state(logic::BUTTONS))
    return 22;
  buttons.deactivate();
  buttons.configure_button(std::vector<double>(12, 3.), 2);
  buttons.apply(settings, 1.);
  if (buttons.activate() || !buttons.set_state(logic::BUTTONS))
    return 22;
  inputs = {};
  inputs.ankle_torque_projection = -1.;
  double previous = 0.;
  const double step = .001 / settings.inertia;
  inputs.ankle_wrench = {50., 0., 7., true};
  // Digital level and expected torque at full angular gain.
  inputs.angle.position = .09;
  for (const auto row : {std::array<double, 2>{1, 0}, {0, 0}, {0, 0},
                         {1, 3}, {1, 3}, {0, 3}, {0, 3}, {1, 3},
                         {0, 3}, {0, 3}, {1, 6}}) {
    inputs.buttons[0] = true;
    inputs.buttons[3] = row[0] == 1.;
    const auto result = buttons.update(inputs, 7., .001);
    if (result.error ||
        std::abs(result.velocity_command - previous - row[1] * step) > 1e-12)
      return 22;
    previous = result.velocity_command;
  }
  const auto trace = [&](std::string_view field) {
    double result = logic::Unavailable;
    buttons.for_each_introspection_value(
        [&](const char *name, const double *value) {
          if (field == name)
            result = *value;
        });
    return result;
  };
  // Both pulses are still playing at full angular gain.
  for (const double gain : {-1., 2., 0.}) {
    settings.button_torque_gain = gain;
    buttons.apply(settings, 1.);
    const auto result = buttons.update(inputs, 7., .001);
    if (result.error ||
        std::abs(result.velocity_command - previous - gain * 6. * step) > 1e-12 ||
        trace("button_csv_torque_nm") != 6. ||
        trace("button_scaled_torque_nm") != gain * 6.)
      return 22;
    previous = result.velocity_command;
  }
  // Start with empty prediction history to check soft-limit attenuation.
  buttons.deactivate();
  settings.button_torque_gain = 2.;
  buttons.apply(settings, 1.);
  if (buttons.activate() || !buttons.set_state(logic::BUTTONS))
    return 22;
  inputs.angle.position = .13;
  inputs.buttons[3] = false;
  if (buttons.update(inputs, 7., .001).error ||
      buttons.update(inputs, 7., .001).error)
    return 22;
  inputs.buttons[3] = true;
  const auto attenuated = buttons.update(inputs, 7., .001);
  const double applied = 6. * (1. - .01 / .0174);
  if (attenuated.error || trace("button_csv_torque_nm") != 3. ||
      trace("button_scaled_torque_nm") != 6. ||
      !(std::abs(trace("button_applied_torque_nm") - applied) < 1e-12) ||
      !(std::abs(trace("net_torque_nm") - applied) < 1e-12))
    return 22;
  inputs.buttons[3].reset();
  const auto invalid_button = buttons.update(inputs, 7., .001);
  if (!invalid_button.error || invalid_button.velocity_command != 0. ||
      !std::isnan(trace("button_applied_torque_nm")))
    return 22;

  settings.button_torque_gain = 1.;
  buttons.apply(settings, 1.);
  for (const double angle : {0., .035, -.035}) {
    buttons.deactivate();
    if (buttons.activate() || !buttons.set_state(logic::BUTTONS))
      return 22;
    inputs.angle.position = angle;
    inputs.buttons[3] = false;
    if (buttons.update(inputs, 7., .001).velocity_command != 0. ||
        buttons.update(inputs, 7., .001).velocity_command != 0.)
      return 22;
    inputs.buttons[3] = true;
    const auto pulse = buttons.update(inputs, 7., .001);
    const double torque = angle == 0. ? 0. : 1.5;
    if (pulse.error || std::abs(pulse.velocity_command - torque * step) > 1e-12)
      return 22;
  }

  logic::InvertedPendulumLogic switchable;
  logic::Parameters switch_parameters;
  switch_parameters.gravity = 0.;
  switch_parameters.time_torque_damping_s = 0.;
  if (logic::InvertedPendulumLogic::prepare(switch_parameters, settings))
    return 23;
  settings.viscosity = settings.inertia;
  switchable.apply(settings, switch_parameters.max_rate_rad_s);
  if (switchable.activate() || !switchable.set_state(logic::PENDULUM_ACTIVE))
    return 23;

  inputs = {};
  inputs.ankle_wrench = {0., 0., 8., true};
  const auto tick = [&](double expected_rate, double period_s = .001) {
    const auto result = switchable.update(inputs, 8., period_s);
    return !result.error &&
           std::abs(result.velocity_command - expected_rate) < 1e-12;
  };
  if (!tick(0.))
    return 23;
  settings.feed_forward = true;
  switchable.apply(settings, switch_parameters.max_rate_rad_s);
  inputs.angle.velocity = .02;
  if (!tick(-.00002)) // Still using measured velocity during balance.
    return 23;

  inputs.angle.velocity = 0.;
  if (!switchable.set_state(logic::RETURN_TO_HOME) || !tick(0.) ||
      !switchable.set_state(logic::PENDULUM_ACTIVE))
    return 23;
  settings.gravity = 9.81;
  switchable.apply(settings, switch_parameters.max_rate_rad_s);
  const double gravity_acceleration =
      .971 * settings.mass * settings.gravity * settings.com_height / settings.inertia;
  inputs.angle = {.005, .02};
  const double seeded_rate = .02 + .001 * (gravity_acceleration * .005 - .02);
  if (!tick(seeded_rate))
    return 23;

  settings.feed_forward = false;
  switchable.apply(settings, switch_parameters.max_rate_rad_s);
  inputs.angle = {-.01, -.02};
  const double model_position = .005 + .002 * seeded_rate;
  const double model_rate =
      seeded_rate + .002 * (gravity_acceleration * model_position - seeded_rate);
  if (!tick(model_rate, .002))
    return 23;
  settings.gravity = 0.;
  switchable.apply(settings, switch_parameters.max_rate_rad_s);
  inputs.angle = {switch_parameters.hard_upper_angle_rad, 0.};
  if (!tick(0.)) // The measured hard bound stops an outward model command.
    return 23;
  inputs.angle = {};
  if (!switchable.set_state(logic::RETURN_TO_HOME) || !tick(0.))
    return 23;
  for (std::size_t i = 0; i < logic::VelocityHistorySize; ++i)
    if (!tick(0.))
      return 23;
  if (!switchable.set_state(logic::PENDULUM_ACTIVE))
    return 23;
  inputs.angle.velocity = .02;
  if (!tick(-.00002))
    return 23;

  logic::InvertedPendulumLogic prediction;
  logic::Parameters prediction_parameters;
  constexpr double commanded_acceleration = 2.;
  prediction_parameters.gravity = 0.;
  prediction_parameters.max_acceleration_rad_s2 = commanded_acceleration;
  prediction_parameters.time_torque_damping_s = 0.;
  if (logic::InvertedPendulumLogic::prepare(prediction_parameters, settings))
    return 24;
  prediction.apply(settings, 1.);
  if (prediction.activate() || !prediction.set_state(logic::PENDULUM_ACTIVE))
    return 24;
  inputs = {};
  inputs.ankle_wrench = {commanded_acceleration * settings.inertia, 0., 9., true};
  double rate_before_prediction = 0.;
  // More than seven samples to wrap the buffer, with uneven elapsed times.
  for (const double dt : {.001, .002, .001, .003, .001, .001, .002, 0., .001}) {
    const auto sample = prediction.update(inputs, 9., dt);
    if (sample.error)
      return 24;
    rate_before_prediction += commanded_acceleration * dt;
    if (std::abs(sample.velocity_command - rate_before_prediction) > 1e-12)
      return 24;
  }
  settings.viscosity = settings.inertia;
  settings.gravity = 9.81;
  prediction.apply(settings, 1.);
  inputs.ankle_wrench.T_x = 0.;
  const auto predicted = prediction.update(inputs, 9., .002);
  const double average_rate =
      (.006 + .008 + .014 + .016 + .018 + .022 + .024) / 7.;
  const double predicted_angle =
      average_rate * .007 + 0.5 * commanded_acceleration * .007 * .007;
  const double gravity_acceleration_per_rad =
      .971 * settings.mass * settings.gravity * settings.com_height /
      settings.inertia;
  const double expected_prediction = rate_before_prediction +
      (gravity_acceleration_per_rad * predicted_angle -
       commanded_acceleration * .007) * .002;
  if (predicted.error ||
      std::abs(predicted.velocity_command - expected_prediction) > 1e-12)
    return 24;

  prediction.deactivate();
  if (prediction.activate() || !prediction.set_state(logic::PENDULUM_ACTIVE))
    return 24;
  const auto restarted = prediction.update(inputs, 10., .001);
  if (restarted.error || restarted.velocity_command != 0.)
    return 24;
}
