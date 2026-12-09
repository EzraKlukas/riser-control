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
  // need perturbation to be loaded to this object, trigger indices ideally has
  // size set to reflect maximum frequency. Start 500 ms perturbations from csv.
  // implement in state machine
  std::vector<double> perturbation{};
  std::vector<std::size_t> trigger_indices{};
  std::size_t min_cycles_between_pulse;
  double lower_threshold = 0., upper_threshold = 0.;
  double gain = 1., half_range_rad = 0.07; // four deg
  std::size_t cycles_since_last_pulse = 0;

  // run each cycle, multiply by final triggers' contributions
  bool linear_gain(const double theta) {
    if (half_range_rad == 0)
      return false;
    gain = std::clamp(std::abs(theta / half_range_rad), -1.0, 1.0);
    return true;
  }

  // external event tells class button pulsed
  double torque_contribution(bool button_pulse) {
    if (button_pulse && cycles_since_last_pulse >= min_cycles_between_pulse) {
      cycles_since_last_pulse = 0;
    } else {
      ++cycles_since_last_pulse;
      button_pulse = false;
    }
    double torque_contribution = 0.;
    for (std::size_t playback = 0; playback < trigger_indices.size();
         ++playback) {
      if (trigger_indices[playback] > 0 &&
          ++trigger_indices[playback] < perturbation.size()) {
        torque_contribution += trigger_indices[playback];
      } else {
        trigger_indices[playback] = 0.;
        if (button_pulse) {
          ++trigger_indices[playback];
          torque_contribution += trigger_indices[playback];
          button_pulse = false;
        }
      }
    }
    return torque_contribution;
  };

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
    double max_acceleration_rad_s2 = 250.;
    double lower_pendulum_angle_rad = -0.02, upper_pendulum_angle_rad = 0.02;
    double hard_lower_angle_rad = -0.18, hard_upper_angle_rad = 0.18;
    double home_position_rad = 0.;
    double time_torque_damping_s = 1.0;
    std::int64_t torque_delay_ms = 0;
    double cosine_stability_center_rad = 0.;
    double cosine_stability_half_width_rad = 0.01;
    double cosine_stability_strength_rad = 0.;
    bool is_male = true; // for gender-based constants.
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
      if (!std::isfinite(p.time_torque_damping_s) ||
          p.time_torque_damping_s < 0.)
        return "Torque damping time must be nonnegative";
      if (p.torque_delay_ms < 0 || p.torque_delay_ms > MaxTorqueDelayMs)
        return "Torque delay must be between 0 and 1000 ms";
      if (!std::isfinite(p.mass) || p.mass <= 0.)
        return "Mass must be positive and finite";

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
      if (current == INACTIVE || current == state || is_returning(current))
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

    PendulumState requested_state() const { return requested_state_.load(); }
    bool returning_home() const { return is_returning(requested_state()); }

    void deactivate() {
      requested_state_.store(INACTIVE);
      active_ = false;
    }

    UpdateResult update(const Inputs &inputs, double time_s, double period_s) {
      return update(inputs, time_s, period_s, requested_state());
    }

    UpdateResult update(const Inputs &inputs, double time_s, double period_s,
                        PendulumState requested) {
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
      constexpr double pi = 3.14159265358979232846;
      const double theta = inputs.angle.position;
      const double omega = inputs.angle.velocity;
      store_torque(inputs.ankle_wrench);

      if (inputs.separation_limit && is_balancing(requested)) {
        set_state(RETURN_TO_NEUTRAL);
        requested = RETURN_TO_NEUTRAL;
      }
      if (state_ != requested) {
        if (!(is_balancing(state_) && is_balancing(requested)))
          state_seconds_s = 0.;
        state_ = requested;
        if (is_returning(state_))
          return_target_rad_ =
              state_ == RETURN_TO_HOME ? c.home_position_rad : 0.;
      }

      switch (state_) {
      case BUTTONS: {
        // logic to check pulse on T_x as button 1 and T_y as button 2. T_y
        // should therefore be properly passed through from ankle wrench T_y,
        // and I'll link on the other side of ankle wrench that in plate to
        // wrench I just pass one signal right through, so that T_x and T_y are
        // just analog signals from the button in reality. Reason for keeping it
        // T_x and T_y is just that I don't want to mess with hardware because
        // new digital beckhoff is coming in on Friday so we aren't using analog
        // longterm for buttons anyways. Pulses should be threshold based, just
        // parametrized in here, with max push frequency of f_butmax. The
        // maximal length of the queue will then be csv length in seconds
        // divided by f_butmax.
      }
      case COSINE_STABILITY:
      case PENDULUM_ACTIVE: {
        const auto torque = delayed_torque(c.torque_delay_ms);
        if (!torque) {
          rate_command_rad_s_ = 0.;
          break;
        }
        const double tau_x = *torque;

        // Signed angular displacement beyond the permitted range.
        const double theta_b = std::clamp(theta, c.lower_pendulum_angle_rad,
                                          c.upper_pendulum_angle_rad);

        const double excess = theta - theta_b;
        const double alpha =
            std::clamp(std::abs(excess) / soft_limit_width, 0.0, 1.0);

        double torque_transition_gain = 1.0;

        // Ramp in the measured torque when entering pendulum control.
        if (state_seconds_s < c.time_torque_damping_s) {
          torque_transition_gain =
              (1 - std::cos(pi * state_seconds_s / c.time_torque_damping_s)) /
              2;
        }
        state_seconds_s += period_s;

        // Attenuate user torque only when directed outward.
        const double torque_user =
            torque_transition_gain *
            (excess * tau_x > 0.0 ? (1.0 - alpha) * tau_x : tau_x);

        const double torque_damping = -damping_gain * c.inertia * omega;
        // excess * omega > 0.0 ? -damping_gain * c.inertia * omega : 0.0;

        const double gravity_gain = 0.971 * c.mass * c.gravity * c.com_height;
        const double torque_restoring = -gravity_gain * theta;
        const double torque_out =
            torque_user + alpha * (torque_restoring + torque_damping);

        double cosine_offset = 0.;
        const double distance_from_center =
            theta - c.cosine_stability_center_rad;
        if (state_ == COSINE_STABILITY &&
            std::abs(distance_from_center) <
                c.cosine_stability_half_width_rad) {
          const double phase =
              pi * (distance_from_center / c.cosine_stability_half_width_rad);
          cosine_offset =
              c.cosine_stability_strength_rad * (1. + std::cos(phase));
        }

        const double viscosity = (theta != theta_b) ? 0 : c.viscosity;
        const double acceleration_rad_s2 =
            (gravity_gain * (theta - cosine_offset) - viscosity * omega +
             torque_out) /
            c.inertia;
        const double max_acceleration = c.max_acceleration_rad_s2;
        const double limited_acceleration = std::clamp(
            acceleration_rad_s2, -max_acceleration, max_acceleration);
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
        return_to_position(theta, omega, period_s);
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
    static bool is_balancing(PendulumState state) {
      return state == PENDULUM_ACTIVE || state == COSINE_STABILITY;
    }

    static bool is_returning(PendulumState state) {
      return state == RETURN_TO_HOME || state == RETURN_TO_NEUTRAL;
    }

    struct TimedTorque {
      double time_s = 0., torque = 0.;
    };

    void store_torque(const TorqueSample &sample) {
      const auto capacity = torque_history_.size();
      auto &newest = torque_history_[(torque_next_ + capacity - 1) % capacity];
      if (torque_count_ && sample.sample_time_s == newest.time_s) {
        newest.torque = sample.T_x;
        return;
      }
      if (torque_count_ && sample.sample_time_s < newest.time_s)
        torque_count_ = 0;
      torque_history_[torque_next_] = {sample.sample_time_s, sample.T_x};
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
        rate_command_rad_s_ = side * std::min({std::max(0., outward_command) *
                                                   std::exp(-dt / ramp_time_s),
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
    double rate_command_rad_s_ = 0.;
    PendulumState state_ = HOLDING;
    static_assert(std::atomic<PendulumState>::is_always_lock_free);
    std::atomic<PendulumState> requested_state_{INACTIVE};
    double state_seconds_s = 0.;
    double return_target_rad_ = 0.;
    // One second at 1 kHz with room for faster reads and jitter.
    std::array<TimedTorque, 1028> torque_history_{};
    std::size_t torque_next_ = 0, torque_count_ = 0;
    Configuration configuration_;
  };
} // namespace riser_inverted_pendulum_controller::logic
