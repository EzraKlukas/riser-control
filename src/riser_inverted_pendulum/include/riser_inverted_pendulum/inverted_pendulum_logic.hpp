#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

namespace riser_inverted_pendulum_controller::logic {

inline constexpr double Unavailable = std::numeric_limits<double>::quiet_NaN();
inline constexpr std::int64_t MaxTorqueDelayMs = 1000;
inline constexpr std::size_t VelocityHistorySize = 7;
inline constexpr double PredictionHorizonS = 0.007;
inline constexpr std::size_t ButtonCount = 4;
inline constexpr std::size_t TorqueButtonIndex = 3; // Digital input button 4.

// will expand, sub state-machines as necessary.
// services the main mechanism for switching between states.
enum PendulumState {
  INACTIVE,
  HOLDING,
  PENDULUM_ACTIVE,
  COSINE_STABILITY,
  BUTTONS,
  RETURN_TO_HOME,
  RETURN_TO_NEUTRAL
};

struct Button {
  std::vector<double> perturbation;
  std::vector<std::size_t> trigger_indices;
  std::size_t cooldown_cycles = 1, cooldown_left = 0, low_cycles = 0;

  void reset() {
    std::fill(trigger_indices.begin(), trigger_indices.end(),
              perturbation.size());
    cooldown_left = low_cycles = 0;
  }

  double torque_contribution(bool high) {
    bool pressed = false;
    if (cooldown_left > 0) {
      --cooldown_left;
    } else if (high) {
      pressed = low_cycles == cooldown_cycles;
      low_cycles = 0;
      if (pressed)
        cooldown_left = cooldown_cycles;
    } else if (low_cycles < cooldown_cycles) {
      ++low_cycles;
    }

    double torque = 0.;
    for (auto &index : trigger_indices) {
      if (pressed && index == perturbation.size()) {
        index = 0;
        pressed = false;
      }
      if (index < perturbation.size())
        torque += perturbation[index++];
    }
    return torque;
  }
};

struct TorqueSample {
  double T_x = Unavailable;
  double T_y = Unavailable;
  double sample_time_s = Unavailable;
  bool valid = false;
};

struct JointSample {
  double position, velocity, effort = Unavailable;
};

struct Inputs {
  TorqueSample ankle_wrench;
  JointSample angle;
  std::array<std::optional<bool>, ButtonCount> buttons;
  bool reverse_limit = false, forward_limit = false;
  bool separation_limit = false;
  double ankle_torque_projection = 1.;
};

struct VelocityHistory {
  struct Sample {
    double rate_rad_s = 0.;
    double period_s = 0.; // Elapsed time since the preceding sample.
  };

  std::array<Sample, VelocityHistorySize> samples{};
  std::size_t next = 0;
  std::size_t count = 0;

  void push(double rate_rad_s, double period_s) {
    if (count && period_s == 0.) {
      // Keep the latest command for this sample time without shortening the
      // history.
      samples[(next + samples.size() - 1) % samples.size()].rate_rad_s =
          rate_rad_s;
      return;
    }
    samples[next] = {rate_rad_s, period_s};
    next = (next + 1) % samples.size();
    count = std::min(count + 1, samples.size());
  }

  double average_rate_rad_s() const {
    double sum = 0.;
    for (const auto &sample : samples)
      sum += sample.rate_rad_s;
    return sum / samples.size();
  }

  double average_acceleration_rad_s2() const {
    const auto oldest = (next + samples.size() - count) % samples.size();
    const auto newest = (next + samples.size() - 1) % samples.size();
    double elapsed_s = 0.;
    for (std::size_t i = 1; i < count; ++i)
      elapsed_s += samples[(oldest + i) % samples.size()].period_s;
    return elapsed_s > 0.
               ? (samples[newest].rate_rad_s - samples[oldest].rate_rad_s) /
                     elapsed_s
               : 0.;
  }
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
  double max_rate_rad_s = 0.2181662; // DO NOT TOUCH!!!!
  double max_acceleration_rad_s2 = 1.04719755;
  double lower_pendulum_angle_rad = -0.02, upper_pendulum_angle_rad = 0.02;
  double hard_lower_angle_rad = -0.18, hard_upper_angle_rad = 0.18;
  double home_position_rad = 0.;
  double time_torque_damping_s = 1.0;
  std::int64_t torque_delay_ms = 0;
  double cosine_stability_center_rad = 0.;
  double cosine_stability_half_width_rad = 0.01;
  double cosine_stability_strength_rad = 0.;
  double button_torque_gain = 1.;
  bool is_male = true; // for gender-based constants.
  bool feed_forward = false;
  // to add and implement later: inertia gain, footplate scaling, backboard
  // scaling, ml scaling, b scaling, halt-based params, ankle width,
  // stance width, soft upper and lower limits, load stiffness gain
};

struct Configuration {
  double viscosity = 0.;
  double gravity = 9.81;
  double mass = 70.;
  double inertia = 0.;
  double max_rate_rad_s = 0.;
  double max_acceleration_rad_s2 = 250.;
  double com_height = 0.; // relative to floor
  double lower_pendulum_angle_rad = -0.02, upper_pendulum_angle_rad = 0.02;
  double hard_lower_angle_rad = -0.18, hard_upper_angle_rad = 0.18;
  double home_position_rad = 0.;
  double time_torque_damping_s = 1.0;
  std::int64_t torque_delay_ms = 0;
  double cosine_stability_center_rad = 0.;
  double cosine_stability_half_width_rad = 0.01;
  double cosine_stability_strength_rad = 0.;
  double button_torque_gain = 1.;
  bool feed_forward = false;

  bool ml = false;
  bool ap = true;
};

class InvertedPendulumLogic {
public:
  static const char *prepare(const Parameters &p, Configuration &next) {
    if (!std::isfinite(p.height) || p.height <= 0.)
      return "Height must be positive and finite";
    if (!std::isfinite(p.viscosity))
      return "Viscosity must be finite";
    if (!std::isfinite(p.gravity))
      return "Gravity must be finite";
    if (!std::isfinite(p.max_rate_rad_s) || p.max_rate_rad_s < 0.)
      return "Maximum angular rate must be finite and nonnegative";
    if (!std::isfinite(p.max_acceleration_rad_s2) ||
        p.max_acceleration_rad_s2 < 0.)
      return "Maximum angular acceleration must be finite and nonnegative";
    if (!std::isfinite(p.lower_pendulum_angle_rad) ||
        !std::isfinite(p.upper_pendulum_angle_rad) ||
        p.lower_pendulum_angle_rad >= 0 || p.upper_pendulum_angle_rad <= 0)
      return "Pendulum angle limits must be finite and straddle zero";
    if (!std::isfinite(p.home_position_rad) ||
        p.home_position_rad < p.lower_pendulum_angle_rad ||
        p.home_position_rad > p.upper_pendulum_angle_rad)
      return "Home position must be within the pendulum angle limits";
    if (!std::isfinite(p.hard_lower_angle_rad) ||
        !std::isfinite(p.hard_upper_angle_rad) ||
        p.hard_lower_angle_rad >= p.lower_pendulum_angle_rad ||
        p.hard_upper_angle_rad <= p.upper_pendulum_angle_rad)
      return "Hard angle limits must be finite and outside the soft limits";
    if (!std::isfinite(p.time_torque_damping_s) || p.time_torque_damping_s < 0.)
      return "Torque damping time must be nonnegative";
    if (p.torque_delay_ms < 0 || p.torque_delay_ms > MaxTorqueDelayMs)
      return "Torque delay must be between 0 and 1000 ms";
    if (!std::isfinite(p.mass) || p.mass <= 0.)
      return "Mass must be positive and finite";
    if (!std::isfinite(p.button_torque_gain))
      return "Button torque gain must be finite";

    if (!std::isfinite(p.cosine_stability_center_rad) ||
        !std::isfinite(p.cosine_stability_half_width_rad) ||
        p.cosine_stability_half_width_rad <= 0. ||
        !std::isfinite(2. * p.cosine_stability_strength_rad))
      return "Cosine center and peak must be finite, and half-width must be "
             "positive and finite";

    next.viscosity = p.viscosity;
    next.gravity = p.gravity;
    next.mass = p.mass;
    next.max_rate_rad_s = p.max_rate_rad_s;
    next.max_acceleration_rad_s2 = p.max_acceleration_rad_s2;
    next.lower_pendulum_angle_rad = p.lower_pendulum_angle_rad;
    next.upper_pendulum_angle_rad = p.upper_pendulum_angle_rad;
    next.hard_lower_angle_rad = p.hard_lower_angle_rad;
    next.hard_upper_angle_rad = p.hard_upper_angle_rad;
    next.home_position_rad = p.home_position_rad;
    next.time_torque_damping_s = p.time_torque_damping_s;
    next.torque_delay_ms = p.torque_delay_ms;
    next.cosine_stability_center_rad = p.cosine_stability_center_rad;
    next.cosine_stability_half_width_rad = p.cosine_stability_half_width_rad;
    next.cosine_stability_strength_rad = p.cosine_stability_strength_rad;
    next.button_torque_gain = p.button_torque_gain;
    next.feed_forward = p.feed_forward;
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

  void configure_button(std::vector<double> trajectory,
                        std::size_t cooldown_cycles) {
    button_.perturbation.swap(trajectory);
    button_.cooldown_cycles = cooldown_cycles;
    // Reserve playback slots before activation so accepted presses can overlap.
    const auto n = button_.perturbation.size();
    button_.trigger_indices.resize(n ? 1 + (n - 1) / cooldown_cycles : 0);
    button_.reset();
    button_configured_.store(n != 0);
  }

  bool set_state(PendulumState state) {
    auto current = requested_state_.load();
    if (current == INACTIVE || current == state || is_returning(current) ||
        (state == BUTTONS && !button_configured_.load()))
      return false;
    return requested_state_.compare_exchange_strong(current, state);
  }

  const char *activate() {
    if (configuration_.max_rate_rad_s <= 0.)
      return "Logic has not been configured";
    rate_command_rad_s_ = 0.;
    state_seconds_s = 0.;
    torque_history_.fill({});
    torque_next_ = torque_count_ = 0;
    active_ = true;
    state_ = HOLDING;
    requested_state_.store(HOLDING);
    return nullptr;
  }

  const Configuration &configuration() const { return configuration_; }

  template <class Visit>
  void for_each_introspection_value(Visit &&visit) const {
    visit("button_csv_torque_nm", &introspection_.button_csv_torque_nm);
    visit("button_scaled_torque_nm", &introspection_.button_scaled_torque_nm);
    visit("button_applied_torque_nm", &introspection_.button_applied_torque_nm);
    visit("input_torque_nm", &introspection_.input_torque_nm);
    visit("user_torque_nm", &introspection_.user_torque_nm);
    visit("soft_limit_restoring_torque_nm",
          &introspection_.soft_limit_restoring_torque_nm);
    visit("soft_limit_damping_torque_nm",
          &introspection_.soft_limit_damping_torque_nm);
    visit("gravity_torque_nm", &introspection_.gravity_torque_nm);
    visit("viscous_torque_nm", &introspection_.viscous_torque_nm);
    visit("net_torque_nm", &introspection_.net_torque_nm);
  }

  void clear_introspection() { introspection_ = {}; }

  PendulumState requested_state() const { return requested_state_.load(); }
  bool returning_home() const { return is_returning(requested_state()); }

  void deactivate() {
    requested_state_.store(INACTIVE);
    active_ = false;
    velocity_history_ = {};
    clear_introspection();
  }

  UpdateResult update(const Inputs &inputs, double time_s, double period_s) {
    return update(inputs, time_s, period_s, requested_state());
  }

  UpdateResult update(const Inputs &inputs, double time_s, double period_s,
                      PendulumState requested) {
    clear_introspection();
    UpdateResult result;
    const Configuration &c = configuration_;
    const auto &wrench = inputs.ankle_wrench;
    const double torque = c.ap ? wrench.T_x : wrench.T_y;
    if (!active_ || !wrench.valid || !std::isfinite(torque) ||
        !std::isfinite(wrench.sample_time_s) ||
        !std::isfinite(inputs.angle.position) ||
        !std::isfinite(inputs.angle.velocity) || !std::isfinite(time_s) ||
        !std::isfinite(period_s) || period_s < 0.) {
      result.error = "Invalid state for the inverted pendulum";
      return result;
    }
    constexpr double soft_limit_width = 0.0174; // rad (~1 deg)
    constexpr double damping_gain = 15.0;       // 1/s
    constexpr double pi = 3.14159265358979232846;
    store_torque(wrench.sample_time_s, inputs.ankle_torque_projection * torque);
    if (inputs.separation_limit && is_balancing(requested)) {
      set_state(RETURN_TO_NEUTRAL);
      requested = RETURN_TO_NEUTRAL;
    }

    // Switch before leaving HOLDING and seed from the latest measured state.
    if (state_ == HOLDING) {
      feed_forward_ = c.feed_forward;
      position_command_rad_ = inputs.angle.position;
      if (feed_forward_ && is_balancing(requested))
        rate_command_rad_s_ = inputs.angle.velocity;
    } else if (feed_forward_) {
      position_command_rad_ += period_s * rate_command_rad_s_;
    }

    if (state_ != requested) {
      if (requested == BUTTONS)
        button_.reset();
      if (!(is_balancing(state_) && is_balancing(requested)))
        state_seconds_s = 0.;
      state_ = requested;
      if (is_returning(state_))
        return_target_rad_ =
            state_ == RETURN_TO_HOME ? c.home_position_rad : 0.;
    }

    switch (state_) {
    case BUTTONS:
    case COSINE_STABILITY:
    case PENDULUM_ACTIVE: {
      double theta = position_command_rad_;
      double omega = rate_command_rad_s_;
      if (!feed_forward_) {
        const double acceleration =
            velocity_history_.average_acceleration_rad_s2();
        theta = inputs.angle.position +
                velocity_history_.average_rate_rad_s() * PredictionHorizonS +
                0.5 * acceleration * PredictionHorizonS * PredictionHorizonS;
        omega = inputs.angle.velocity + acceleration * PredictionHorizonS;
      }
      const bool button_mode = state_ == BUTTONS;
      double tau = 0.;
      if (button_mode) {
        const auto &button = inputs.buttons[TorqueButtonIndex];
        if (!button.has_value()) {
          button_.reset();
          result.error = "Invalid digital input for button 4";
          return result;
        }
        constexpr double full_gain_angle_rad = 0.07;
        const double angle_gain =
            std::min(std::abs(theta) / full_gain_angle_rad, 1.);
        const double csv_torque = button_.torque_contribution(*button);
        tau = csv_torque * (c.button_torque_gain * angle_gain);
        if (!std::isfinite(tau)) {
          result.error = "Button torque is nonfinite";
          return result;
        }
        introspection_.button_csv_torque_nm = csv_torque;
        introspection_.button_scaled_torque_nm = tau;
      } else if (const auto torque = delayed_torque(c.torque_delay_ms)) {
        tau = *torque;
      } else {
        rate_command_rad_s_ = 0.;
        break;
      }

      introspection_.input_torque_nm = tau;

      // Signed angular displacement beyond the permitted range.
      const double theta_b = std::clamp(theta, c.lower_pendulum_angle_rad,
                                        c.upper_pendulum_angle_rad);
      const double excess = theta - theta_b;
      const double alpha =
          std::clamp(std::abs(excess) / soft_limit_width, 0.0, 1.0);

      double torque_transition_gain = 1.0;

      // Ramp in the measured torque when entering pendulum control.
      if (!button_mode && state_seconds_s < c.time_torque_damping_s) {
        torque_transition_gain =
            (1 - std::cos(pi * state_seconds_s / c.time_torque_damping_s)) / 2;
      }
      state_seconds_s += period_s;

      // Attenuate user torque only when directed outward.
      const double torque_user =
          torque_transition_gain *
          (excess * tau > 0.0 ? (1.0 - alpha) * tau : tau);

      introspection_.user_torque_nm = torque_user;
      if (button_mode)
        introspection_.button_applied_torque_nm = torque_user;

      const double torque_damping = -damping_gain * c.inertia * omega;

      const double gravity_gain = 0.971 * c.mass * c.gravity * c.com_height;
      const double torque_restoring = -gravity_gain * theta;
      const double torque_out =
          torque_user + alpha * (torque_restoring + torque_damping);

      introspection_.soft_limit_restoring_torque_nm = alpha * torque_restoring;
      introspection_.soft_limit_damping_torque_nm = alpha * torque_damping;
      double cosine_offset = 0.;
      const double distance_from_center = theta - c.cosine_stability_center_rad;
      if (state_ == COSINE_STABILITY &&
          std::abs(distance_from_center) < c.cosine_stability_half_width_rad) {
        const double phase =
            pi * (distance_from_center / c.cosine_stability_half_width_rad);
        cosine_offset =
            c.cosine_stability_strength_rad * (1. + std::cos(phase));
      }

      const double viscosity = (theta != theta_b) ? 0 : c.viscosity;
      const double gravity_torque = gravity_gain * (theta - cosine_offset);
      const double viscous_resistance = viscosity * omega;
      const double net_torque =
          gravity_torque - viscous_resistance + torque_out;
      introspection_.gravity_torque_nm = gravity_torque;
      introspection_.viscous_torque_nm = -viscous_resistance;
      introspection_.net_torque_nm = net_torque;
      const double acceleration_rad_s2 = net_torque / c.inertia;
      const double max_acceleration = c.max_acceleration_rad_s2;
      const double limited_acceleration =
          std::clamp(acceleration_rad_s2, -max_acceleration, max_acceleration);
      const double next_rate_rad_s =
          rate_command_rad_s_ + limited_acceleration * period_s;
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
    case HOLDING:
      rate_command_rad_s_ = 0.;
      break;
    case RETURN_TO_HOME:
    case RETURN_TO_NEUTRAL:
      return_to_position(inputs.angle.position, inputs.angle.velocity,
                         period_s);
      break;
    }

    if ((rate_command_rad_s_ < 0 &&
         (inputs.reverse_limit ||
          inputs.angle.position <= c.hard_lower_angle_rad)) ||
        (rate_command_rad_s_ > 0 &&
         (inputs.forward_limit ||
          inputs.angle.position >= c.hard_upper_angle_rad)))
      rate_command_rad_s_ = 0;
    result.velocity_command = rate_command_rad_s_;
    velocity_history_.push(rate_command_rad_s_, period_s);
    return result;
  }

private:
  struct Introspection {
    double button_csv_torque_nm = Unavailable;
    double button_scaled_torque_nm = Unavailable;
    double button_applied_torque_nm = Unavailable;
    double input_torque_nm = Unavailable;
    double user_torque_nm = Unavailable;
    double soft_limit_restoring_torque_nm = Unavailable;
    double soft_limit_damping_torque_nm = Unavailable;
    double gravity_torque_nm = Unavailable;
    double viscous_torque_nm = Unavailable;
    double net_torque_nm = Unavailable;
  } introspection_;

  static bool is_balancing(PendulumState state) {
    return state == PENDULUM_ACTIVE || state == COSINE_STABILITY ||
           state == BUTTONS;
  }

  static bool is_returning(PendulumState state) {
    return state == RETURN_TO_HOME || state == RETURN_TO_NEUTRAL;
  }

  struct TimedTorque {
    double time_s = 0., torque = 0.;
  };

  void store_torque(double sample_time_s, double torque) {
    const auto capacity = torque_history_.size();
    auto &newest = torque_history_[(torque_next_ + capacity - 1) % capacity];
    if (torque_count_ && sample_time_s == newest.time_s) {
      newest.torque = torque;
      return;
    }
    if (torque_count_ && sample_time_s < newest.time_s)
      torque_count_ = 0;
    torque_history_[torque_next_] = {sample_time_s, torque};
    torque_next_ = (torque_next_ + 1) % capacity;
    torque_count_ = std::min(torque_count_ + 1, capacity);
  }

  std::optional<double> delayed_torque(std::int64_t delay_ms) const {
    const auto capacity = torque_history_.size();
    const auto oldest = (torque_next_ + capacity - torque_count_) % capacity;
    const auto &newest =
        torque_history_[(torque_next_ + capacity - 1) % capacity];
    if (delay_ms == 0)
      return newest.torque;
    // Allow one ULP for rounding when subtracting the delay from a ROS stamp.
    const double cutoff =
        std::nextafter(newest.time_s - delay_ms * 0.001,
                       std::numeric_limits<double>::infinity());
    std::size_t first = 0, last = torque_count_;
    while (first < last) {
      const auto middle = first + (last - first) / 2;
      if (torque_history_[(oldest + middle) % capacity].time_s <= cutoff)
        first = middle + 1;
      else
        last = middle;
    }
    if (first == 0)
      return std::nullopt;
    return torque_history_[(oldest + first - 1) % capacity].torque;
  }

  void return_to_position(double theta, double omega, double dt) {
    constexpr double ramp_time_s = 0.5;
    constexpr double return_rate_rad_s = 0.05;
    constexpr double angle_tolerance_rad = 0.002;
    constexpr double rate_tolerance_rad_s = 0.001;
    const double error = theta - return_target_rad_;
    const double distance = std::abs(error);
    if (distance <= angle_tolerance_rad &&
        std::abs(omega) <= rate_tolerance_rad_s) {
      state_ = HOLDING;
      rate_command_rad_s_ = 0.;
      requested_state_.store(HOLDING);
      return;
    }

    const double side = std::copysign(1., error);
    const double outward_rate = side * omega;
    const double outward_command = side * rate_command_rad_s_;
    if (outward_rate > rate_tolerance_rad_s ||
        outward_command > rate_tolerance_rad_s) {
      const auto &c = configuration_;
      const double hard_limit =
          side > 0. ? c.hard_upper_angle_rad : c.hard_lower_angle_rad;
      // Reserve one sample of measured travel and half the remaining room.
      const double room = std::max(0., side * (hard_limit - theta) -
                                           std::max(0., outward_rate) * dt);
      const double ceiling = room / (2. * ramp_time_s); // max speed
      rate_command_rad_s_ =
          side *
          std::min({std::max(0., outward_command) * std::exp(-dt / ramp_time_s),
                    ceiling, c.max_rate_rad_s});
      state_seconds_s = 0.;
      return;
    }

    const auto ramp = [](double progress) {
      const double u = std::clamp(progress, 0., 1.);
      return std::min(u * u * u * (10. + u * (-15. + 6. * u)), 1.);
    };
    const double speed =
        std::min(return_rate_rad_s, configuration_.max_rate_rad_s);
    state_seconds_s = std::min(state_seconds_s + dt, ramp_time_s);
    rate_command_rad_s_ =
        -side * std::min(speed * ramp(state_seconds_s / ramp_time_s) *
                             ramp(distance / speed / ramp_time_s),
                         distance / std::max(ramp_time_s, dt));
  }

  bool active_ = false;
  bool feed_forward_ = false;
  double rate_command_rad_s_ = 0.;
  double position_command_rad_ = 0.;
  PendulumState state_ = HOLDING;
  static_assert(std::atomic<PendulumState>::is_always_lock_free);
  std::atomic<PendulumState> requested_state_{INACTIVE};
  double state_seconds_s = 0.;
  double return_target_rad_ = 0.;
  // One second at 1 kHz with room for faster reads and jitter.
  std::array<TimedTorque, 1028> torque_history_{};
  std::size_t torque_next_ = 0, torque_count_ = 0;
  VelocityHistory velocity_history_;
  Configuration configuration_;
  Button button_;
  std::atomic<bool> button_configured_{false};
};
} // namespace riser_inverted_pendulum_controller::logic
