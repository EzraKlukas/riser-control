#pragma once

#include <algorithm>
#include <cmath>
#include <riser_kinematics/mapping.hpp>

namespace riser_hardware {
struct PitchTransmission {
  riser_kinematics::Axis mapping;
  double zero_m = 0, lower_m = 0, upper_m = 0;
  double cad_lower_m = 0, cad_upper_m = 0;
  double rate_limit = 0, position_gain = 0;
  double neutral_cad = 0, neutral_stroke = 0, angle_sign = 1, encoder_sign = 1;
  double position = 0, velocity = 0, valid = 0, jacobian = 0;
  double forward_limit = 0, reverse_limit = 0;
  double position_command = 0, velocity_command = 0;
  bool homed = false, positive_encoder_increases_angle = false;

  bool configure(riser_kinematics::AxisIndex axis, riser_kinematics::Domain angles,
                 double rate, double gain, double neutral, double mechanism_sign,
                 double stroke_sign) {
    using namespace riser_kinematics;
    if (!(angles.lower < 0 && angles.upper > 0) || !std::isfinite(rate) ||
        rate <= 0 || !std::isfinite(gain) || gain < 0 ||
        std::abs(stroke_sign) != 1 ||
        mapping.configure(canonical_geometry()[axis],
                          {angles.lower + neutral, angles.upper + neutral}) != Error::None)
      return false;
    const auto zero = mapping.forward(neutral);
    const auto lo = mapping.forward(angles.lower + neutral);
    const auto hi = mapping.forward(angles.upper + neutral);
    if (!zero || !lo || !hi || lo.jacobian * hi.jacobian <= 0)
      return false;
    neutral_cad = neutral;
    neutral_stroke = zero.position;
    angle_sign = mechanism_sign;
    encoder_sign = stroke_sign;
    positive_encoder_increases_angle = zero.jacobian * angle_sign * encoder_sign > 0.;
    const double low = encoder_sign * (lo.position - neutral_stroke);
    const double high = encoder_sign * (hi.position - neutral_stroke);
    cad_lower_m = std::min(low, high);
    cad_upper_m = std::max(low, high);
    rate_limit = rate;
    position_gain = gain;
    return true;
  }

  void establish_reference(double midpoint, double half_travel) {
    homed = std::isfinite(midpoint) && std::isfinite(half_travel) &&
            half_travel > 0;
    if (!homed)
      return;
    zero_m = midpoint;
    lower_m = midpoint + std::max(-half_travel, cad_lower_m);
    upper_m = midpoint + std::min(half_travel, cad_upper_m);
  }

  void read(bool feedback, double carriage_m, double carriage_rate,
            double reverse = 0, double forward = 0) {
    homed &= feedback;
    forward_limit = positive_encoder_increases_angle ? forward : reverse;
    reverse_limit = positive_encoder_increases_angle ? reverse : forward;
    if (homed) {
      const auto angle =
          mapping.inverse(neutral_stroke + encoder_sign * (carriage_m - zero_m),
                          neutral_cad + angle_sign * position,
                          encoder_sign * carriage_rate);
      if (angle) {
        position = angle_sign * (angle.position - neutral_cad);
        velocity = angle_sign * angle.velocity;
        // Encoder metres per mechanism radian.
        jacobian = angle.jacobian * angle_sign * encoder_sign;
        valid = 1;
        return;
      }
    }
    position = velocity = valid = jacobian = 0;
  }

  double carriage_command(bool use_position, double carriage_m,
                          double max_speed) const {
    if (!valid)
      return NAN;
    double speed = jacobian * velocity_command;
    if (use_position) {
      const auto target = mapping.forward(
          neutral_cad + angle_sign * position_command);
      if (!target)
        return NAN;
      const double setpoint =
          std::clamp(zero_m + encoder_sign * (target.position - neutral_stroke),
                     lower_m, upper_m);
      speed = (setpoint - carriage_m) * position_gain;
    }
    if (!std::isfinite(speed))
      return NAN;
    if ((speed < 0 && carriage_m <= lower_m) ||
        (speed > 0 && carriage_m >= upper_m))
      return 0;
    const double limit = std::min(max_speed, std::abs(jacobian) * rate_limit);
    return std::clamp(speed, -limit, limit);
  }
};
} // namespace riser_hardware
