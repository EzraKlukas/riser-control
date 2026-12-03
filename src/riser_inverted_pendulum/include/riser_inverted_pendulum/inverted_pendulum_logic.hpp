#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <limits>

namespace riser_inverted_pendulum_controller::logic {

inline constexpr double Unavailable = std::numeric_limits<double>::quiet_NaN();

// will expand, sub state-machines as necessary.
// services the main mechanism for switching between states.
enum PendulumState { INACTIVE, VERTICAL, PENDULUM_ACTIVE, RETURN_TO_VERTICAL };

struct TorqueSample {
  double T_x, T_y, sample_time_s = Unavailable;
  bool valid = false;
};

struct JointSample {
  double position, velocity, effort = Unavailable;
};

struct Inputs {
  TorqueSample ankle_wrench;
  JointSample angle;
  bool reverse_limit = false, forward_limit = false;
  bool separation_limit = false;
};

struct UpdateResult {
  double velocity_command = 0;
  const char *error = nullptr;
};

struct Parameters {
  double viscosity = 0.; // N m s / rad
  double gravity = 9.81; // m / s²
  double height = 1.65;
  double mass = 70.;
  double max_rate_rad_s = 0.1; // Zero uses the robot model cap.
  double lower_pendulum_angle_rad = -0.02, upper_pendulum_angle_rad = 0.02;
  double hard_lower_angle_rad = -0.18, hard_upper_angle_rad = 0.18;
  bool is_male = true; // for gender-based constants.
  // to add and implement later: inertia gain, footplate scaling, backboard
  // scaling, ml scaling, b scaling, halt-based params, ankle width,
  // stance width, soft upper and lower limits, load stiffness gain, delay_AP,
  // delay_ML
};

struct Configuration {
  double viscosity = 0.;
  double gravity = 9.81;
  double mass = 70.;
  double inertia = 0.;
  double max_rate_rad_s = 0.;
  double com_height = 0.; // relative to floor
  double lower_pendulum_angle_rad = -0.02, upper_pendulum_angle_rad = 0.02;
  double hard_lower_angle_rad = -0.18, hard_upper_angle_rad = 0.18;

  bool ml = true;
  bool ap = true;
};

class InvertedPendulumLogic {
public:
  static const char *prepare(const Parameters &p, Configuration &next) {
    if (!std::isfinite(p.height) || p.height <= 0.)
      return "Height must be positive and finite";
    if (!std::isfinite(p.viscosity))
      return "Viscosity must be finite";
    if (!std::isfinite(p.gravity) || p.gravity < 0.)
      return "Gravity must be finite and nonnegative";
    if (!std::isfinite(p.max_rate_rad_s) || p.max_rate_rad_s < 0.)
      return "Maximum angular rate must be finite and nonnegative";
    if (!std::isfinite(p.lower_pendulum_angle_rad) ||
        !std::isfinite(p.upper_pendulum_angle_rad) ||
        p.lower_pendulum_angle_rad >= 0 || p.upper_pendulum_angle_rad <= 0)
      return "Pendulum angle limits must be finite and straddle zero";
    if (!std::isfinite(p.hard_lower_angle_rad) ||
        !std::isfinite(p.hard_upper_angle_rad) ||
        p.hard_lower_angle_rad >= p.lower_pendulum_angle_rad ||
        p.hard_upper_angle_rad <= p.upper_pendulum_angle_rad)
      return "Hard angle limits must be finite and outside the soft limits";
    if (!std::isfinite(p.mass) || p.mass <= 0.)
      return "Mass must be positive and finite";

    next.viscosity = p.viscosity;
    next.gravity = p.gravity;
    next.mass = p.mass;
    next.max_rate_rad_s = p.max_rate_rad_s;
    next.lower_pendulum_angle_rad = p.lower_pendulum_angle_rad;
    next.upper_pendulum_angle_rad = p.upper_pendulum_angle_rad;
    next.hard_lower_angle_rad = p.hard_lower_angle_rad;
    next.hard_upper_angle_rad = p.hard_upper_angle_rad;
    next.com_height = (p.is_male ? 0.56 : 0.54) * p.height;
    next.inertia = (p.is_male ? 0.35 : 0.33) * p.mass * (p.height * p.height);
    if (!std::isfinite(next.inertia) || next.inertia <= 0.)
      return "Calculated inertia must be positive and finite";
    return nullptr;
  }

  void apply(Configuration next, double model_rate) {
    next.max_rate_rad_s = next.max_rate_rad_s == 0.
                              ? model_rate
                              : std::min(next.max_rate_rad_s, model_rate);
    configuration_ = next;
  }

  bool set_state(PendulumState state) {
    auto current = requested_state_.load();
    if (current == INACTIVE || current == state ||
        current == RETURN_TO_VERTICAL)
      return false;
    return requested_state_.compare_exchange_strong(current, state);
  }

  const char *activate() {
    if (configuration_.max_rate_rad_s <= 0.)
      return "Logic has not been configured";
    rate_command_rad_s_ = 0.;
    active_ = true;
    state_ = VERTICAL;
    requested_state_.store(VERTICAL);
    return nullptr;
  }

  const Configuration &configuration() const { return configuration_; }

  void deactivate() {
    requested_state_.store(INACTIVE);
    active_ = false;
  }

  UpdateResult update(const Inputs &inputs, double time_s, double period_s) {
    UpdateResult result;
    if (!active_ || !inputs.ankle_wrench.valid ||
        !std::isfinite(inputs.ankle_wrench.T_x) ||
        !std::isfinite(inputs.ankle_wrench.sample_time_s) ||
        !std::isfinite(inputs.angle.position) ||
        !std::isfinite(inputs.angle.velocity) || !std::isfinite(time_s) ||
        !std::isfinite(period_s) || period_s < 0.) {
      result.error = "Invalid state for the inverted pendulum";
      return result;
    }
    const Configuration &c = configuration_;

    constexpr double soft_limit_width = 0.0174; // rad (~1 deg)
    constexpr double damping_gain = 15.0;       // 1/s
    const double theta = inputs.angle.position;
    const double omega = inputs.angle.velocity;
    const double tau_x = inputs.ankle_wrench.T_x;

    if (inputs.separation_limit && requested_state_.load() == PENDULUM_ACTIVE)
      set_state(RETURN_TO_VERTICAL);
    const auto requested = requested_state_.load();
    if (state_ != requested) {
      state_ = requested;
      return_elapsed_s_ = 0.;
    }

    switch (state_) {
    case PENDULUM_ACTIVE: {
      // Signed angular displacement beyond the permitted range.
      const double theta_b = std::clamp(theta, c.lower_pendulum_angle_rad,
                                        c.upper_pendulum_angle_rad);

      const double excess = theta - theta_b;
      const double alpha = std::abs(excess) / soft_limit_width;
      // std::clamp(std::abs(excess) / soft_limit_width, 0.0, 1.0);

      // Attenuate user torque only when directed outward.
      const double torque_user =
          excess * tau_x > 0.0 ? (1.0 - alpha) * tau_x : tau_x;

      const double torque_damping = -damping_gain * c.inertia * omega;
      // excess * omega > 0.0 ? -damping_gain * c.inertia * omega : 0.0;

      // Restoring torque using the small-angle approximation.
      const double torque_restoring =
          -0.971 * c.mass * c.gravity * c.com_height * theta;

      const double torque_out =
          torque_user + alpha * (torque_restoring + torque_damping);

      // The sensed reaction torque has the opposite sign to the model input.
      const double acceleration_rad_s2 =
          (0.971 * c.mass * c.gravity * c.com_height * inputs.angle.position -
           c.viscosity * omega + torque_out) /
          c.inertia;
      const double next_rate_rad_s =
          rate_command_rad_s_ + acceleration_rad_s2 * period_s;
      if (!std::isfinite(next_rate_rad_s)) {
        result.error = "Calculated angular command is nonfinite";
        return result;
      }
      // Keep the applied model rate as state so a saturated command cannot
      // accumulate a larger rate behind the Gazebo actuator limit.
      rate_command_rad_s_ =
          std::clamp(next_rate_rad_s, -c.max_rate_rad_s, c.max_rate_rad_s);
      break;
    }
    case INACTIVE:
    case VERTICAL:
      rate_command_rad_s_ = 0.;
      break;
    case RETURN_TO_VERTICAL:
      return_to_vertical(theta, omega, period_s);
      break;
    }

    if ((rate_command_rad_s_ < 0 &&
         (inputs.reverse_limit || theta <= c.hard_lower_angle_rad)) ||
        (rate_command_rad_s_ > 0 &&
         (inputs.forward_limit || theta >= c.hard_upper_angle_rad)))
      rate_command_rad_s_ = 0;
    result.velocity_command = rate_command_rad_s_;
    return result;
  }

private:
  void return_to_vertical(double theta, double omega, double dt) {
    constexpr double ramp_time_s = 0.5;
    constexpr double return_rate_rad_s = 0.05;
    constexpr double angle_tolerance_rad = 0.002;
    constexpr double rate_tolerance_rad_s = 0.001;
    const double distance = std::abs(theta);
    if (distance <= angle_tolerance_rad &&
        std::abs(omega) <= rate_tolerance_rad_s) {
      state_ = VERTICAL;
      rate_command_rad_s_ = 0.;
      requested_state_.store(VERTICAL);
      return;
    }

    const double side = std::copysign(1., theta);
    const double outward_rate = side * omega;
    const double outward_command = side * rate_command_rad_s_;
    if (outward_rate > rate_tolerance_rad_s ||
        outward_command > rate_tolerance_rad_s) {
      const auto &c = configuration_;
      const double limit =
          side > 0. ? c.hard_upper_angle_rad : -c.hard_lower_angle_rad;
      // Reserve one sample of measured travel and half the remaining room.
      const double room =
          std::max(0., limit - distance - std::max(0., outward_rate) * dt);
      const double ceiling = room / (2. * ramp_time_s); // max speed
      rate_command_rad_s_ =
          side *
          std::min({std::max(0., outward_command) * std::exp(-dt / ramp_time_s),
                    ceiling, c.max_rate_rad_s});
      return_elapsed_s_ = 0.;
      return;
    }

    const auto ramp = [](double progress) {
      const double u = std::clamp(progress, 0., 1.);
      return std::min(u * u * u * (10. + u * (-15. + 6. * u)), 1.);
    };
    const double speed =
        std::min(return_rate_rad_s, configuration_.max_rate_rad_s);
    return_elapsed_s_ = std::min(return_elapsed_s_ + dt, ramp_time_s);
    rate_command_rad_s_ =
        -side * std::min(speed * ramp(return_elapsed_s_ / ramp_time_s) *
                             ramp(distance / speed / ramp_time_s),
                         distance / std::max(ramp_time_s, dt));
  }

  bool active_ = false;
  double rate_command_rad_s_ = 0.;
  PendulumState state_ = VERTICAL;
  static_assert(std::atomic<PendulumState>::is_always_lock_free);
  std::atomic<PendulumState> requested_state_{INACTIVE};
  double return_elapsed_s_ = 0.;
  Configuration configuration_;
};
} // namespace riser_inverted_pendulum_controller::logic
