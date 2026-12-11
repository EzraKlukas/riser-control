#pragma once

#include "riser_wrench_aggregation/torque_perturbation.hpp"
#include "riser_wrench_aggregation/transformations.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace riser_wrench_aggregation::logic {
using wrench_transform::Matrix3;
using wrench_transform::Vector3;
using wrench_transform::Wrench;
inline constexpr double Unavailable = std::numeric_limits<double>::quiet_NaN();
// Nanosecond timestamps can round differently when converted to double seconds.
inline constexpr double TimestampToleranceS = 1e-9;

struct WrenchSample {
  Wrench wrench{{Unavailable, Unavailable, Unavailable},
                {Unavailable, Unavailable, Unavailable}};
  double sample_time_s = Unavailable;
  bool valid = false;
};

struct PlateSample {
  Wrench wrench{};
  bool valid = false;
};

struct Inputs {
  PlateSample left;
  PlateSample right;
};

// Variable-length parameter values are checked before conversion to fixed
// sizes.
struct PlateParameters {
  std::vector<double> ankle_to_origin;
  std::vector<double> linear_transform{1., 0., 0., 0., 1., 0., 0., 0., 1.};
  double gain = 1.;
};

struct Parameters {
  PlateParameters left{{0.127, 0.1016, 0.08509}};
  PlateParameters right{{-0.127, 0.1016, 0.08509}};
  std::vector<double> symmetric_transform{1., 0., 0., 0., 1., 0., 0., 0., 1.};
  double ankle_gain = 1.;
  bool same_transformation = true;
  bool same_scaling = true;
  bool custom_transformation = true;
  bool matrix_transformation = true;
  bool scaling = true;
};

struct PlateConfiguration {
  Vector3 ankle_to_origin{};
  double gain = 1.;
};

struct MatrixConfiguration {
  Matrix3 left = wrench_transform::Identity, right = wrench_transform::Identity;
  Matrix3 symmetric = wrench_transform::Identity;
  bool same = true, enabled = true;

  const Matrix3 &for_plate(bool right_plate) const {
    if (!enabled)
      return wrench_transform::Identity;
    if (same)
      return symmetric;
    return right_plate ? right : left;
  }
};

struct Configuration {
  PlateConfiguration left, right;
  MatrixConfiguration matrices;
  double ankle_gain = 1.;
  bool same_scaling = true;
  bool custom_transformation = true;
  bool scaling = true;

  double gain_for_plate(bool right_plate) const {
    if (!scaling)
      return 1.;
    if (same_scaling)
      return ankle_gain;
    return right_plate ? right.gain : left.gain;
  }
};

enum class Capture { None, EmptyTare, StandingTare, Mass };
enum class CaptureResult {
  Pending,
  Success,
  InvalidSample,
  NeedsEmptyTare,
  PlateNotFlat,
  NoLoad,
  Cancelled
};

struct UpdateResult {
  WrenchSample output;
  const char *error = nullptr;
  CaptureResult capture = CaptureResult::Pending;
};

inline bool finite(const Wrench &wrench) {
  const auto valid = [](double value) { return std::isfinite(value); };
  return std::all_of(wrench.force.begin(), wrench.force.end(), valid) &&
         std::all_of(wrench.torque.begin(), wrench.torque.end(), valid);
}

inline bool finite_vector(const std::vector<double> &values, std::size_t size) {
  return values.size() == size &&
         std::all_of(values.begin(), values.end(),
                     [](double value) { return std::isfinite(value); });
}

inline Matrix3 matrix_from_values(const std::vector<double> &values) {
  Matrix3 matrix{};
  for (std::size_t row = 0; row < matrix.size(); ++row)
    std::copy_n(values.begin() + 3 * row, 3, matrix[row].begin());
  return matrix;
}

class WrenchAggregationLogic {
public:
  static const char *prepare_matrices(const Parameters &parameters,
                                      MatrixConfiguration &next) {
    if (!finite_vector(parameters.left.linear_transform, 9) ||
        !finite_vector(parameters.right.linear_transform, 9) ||
        !finite_vector(parameters.symmetric_transform, 9))
      return "Each row-major transformation requires nine finite values";
    next = {matrix_from_values(parameters.left.linear_transform),
            matrix_from_values(parameters.right.linear_transform),
            matrix_from_values(parameters.symmetric_transform),
            parameters.same_transformation, parameters.matrix_transformation};
    return nullptr;
  }

  static const char *prepare(const Parameters &parameters,
                             Configuration &next) {
    if (!finite_vector(parameters.left.ankle_to_origin, 3) ||
        !finite_vector(parameters.right.ankle_to_origin, 3))
      return "Each ankle-to-plate offset requires three finite values";
    if (const auto *error = prepare_matrices(parameters, next.matrices))
      return error;
    if (!std::isfinite(parameters.left.gain) ||
        !std::isfinite(parameters.right.gain) ||
        !std::isfinite(parameters.ankle_gain))
      return "Wrench gains must be finite";
    std::copy_n(parameters.left.ankle_to_origin.begin(), 3,
                next.left.ankle_to_origin.begin());
    std::copy_n(parameters.right.ankle_to_origin.begin(), 3,
                next.right.ankle_to_origin.begin());
    next.left.gain = parameters.left.gain;
    next.right.gain = parameters.right.gain;
    next.ankle_gain = parameters.ankle_gain;
    next.same_scaling = parameters.same_scaling;
    next.custom_transformation = parameters.custom_transformation;
    next.scaling = parameters.scaling;
    return nullptr;
  }

  const char *configure(const Parameters &parameters,
                        PerturbationParameters perturbation = {}) {
    Configuration next;
    PerturbationConfiguration next_perturbation;
    if (const auto *error = prepare(parameters, next))
      return error;
    if (const auto *error = TorquePerturbation::prepare(std::move(perturbation),
                                                        next_perturbation))
      return error;
    return configure(next, next_perturbation);
  }

  const char *configure(const Configuration &next,
                        PerturbationConfiguration &next_perturbation) {
    if (active_)
      return "Deactivate before configuring";
    configuration_ = next;
    perturbation_.apply(next_perturbation);
    perturbation_.reset();
    clear_tare();
    configured_ = true;
    return nullptr;
  }

  const Configuration &configuration() const { return configuration_; }

  bool apply_configuration(const Configuration &next, bool right_enabled) {
    const auto &current = configuration_;
    const auto plate_changed = [&](bool right) {
      return next.matrices.for_plate(right) !=
                 current.matrices.for_plate(right) ||
             next.gain_for_plate(right) != current.gain_for_plate(right) ||
             (right
                  ? next.right.ankle_to_origin != current.right.ankle_to_origin
                  : next.left.ankle_to_origin != current.left.ankle_to_origin);
    };
    const bool changed =
        next.custom_transformation != current.custom_transformation ||
        plate_changed(false) || (right_enabled && plate_changed(true));
    configuration_ = next;
    if (!changed)
      return false;
    clear_tare();
    const bool cancelled = capture_active();
    capture_ = {};
    return cancelled;
  }

  void apply_perturbation(PerturbationConfiguration &next) {
    perturbation_.apply(next);
  }
  bool csv_configured() const { return perturbation_.csv_configured(); }
  bool multisine_configured() const {
    return perturbation_.multisine_configured();
  }

  const char *activate() {
    if (!configured_)
      return "Logic has not been configured";
    // This read-only provider starts invalid. Sensor readiness and timestamp
    // checks belong in update(), which receives the actual control-loop time.
    last_output_ = {};
    invalid_plate_cycles_ = 0;
    active_ = true;
    return nullptr;
  }

  void deactivate() {
    active_ = false;
    capture_ = {};
    reset_perturbation();
  }

  void begin_capture(Capture mode) {
    capture_ = {};
    capture_.mode = mode;
  }

  bool capture_active() const { return capture_.mode != Capture::None; }
  bool capture_needs_flat_plate() const {
    return capture_.mode == Capture::EmptyTare ||
           capture_.mode == Capture::Mass;
  }
  double subject_mass_kg() const { return subject_mass_kg_; }

  double &torque_x_before_perturbation() { return torque_x_before_nm_; }
  bool csv_playing() const { return perturbation_.csv_playing(); }

  template <class Register>
  void register_introspection(Register &&register_value) {
    register_value("torque_x_before_perturbation", &torque_x_before_nm_);
  }

  UpdateResult update(const Inputs &inputs, double read_time_s,
                      double foot_pitch_rad = Unavailable,
                      bool multisine_enabled = false, bool start_csv = false) {
    if (!active_)
      return invalid_update("Logic is inactive");
    if (!inputs.left.valid || !inputs.right.valid ||
        !finite(inputs.left.wrench) || !finite(inputs.right.wrench)) {
      auto result = invalid_update("Plate wrench is unavailable or nonfinite");
      // The controller can activate before EtherCAT has its first sample.
      if (!last_output_.valid || ++invalid_plate_cycles_ <= MaxInvalidPlateCycles) {
        // Keep the last wrench and its original acquisition timestamp.
        result.output = last_output_;
        result.error = nullptr;
      }
      return result;
    }
    invalid_plate_cycles_ = 0;
    if (!std::isfinite(read_time_s) || read_time_s < 0.)
      return invalid_update("Invalid read time");
    auto output = compute_wrench(inputs, read_time_s);
    if (!finite(output.wrench))
      return invalid_update("Aggregated wrench is nonfinite");
    const auto capture = capture_active() ? collect(output, foot_pitch_rad)
                                          : CaptureResult::Pending;
    for (std::size_t i = 0; i < output.wrench.force.size(); ++i) {
      output.wrench.force[i] -= offset_.force[i];
      output.wrench.torque[i] -= offset_.torque[i];
    }
    torque_x_before_nm_ = output.wrench.torque[0];
    output.wrench.torque[0] +=
        perturbation_.update(read_time_s, multisine_enabled, start_csv);
    if (!finite(output.wrench)) {
      reset_perturbation();
      return {{}, "Final ankle wrench is nonfinite", capture};
    }
    last_output_ = output;
    return {output, nullptr, capture};
  }

private:
  struct CaptureWindow {
    Capture mode = Capture::None;
    Wrench mean{};
    double first_time_s = 0.;
    double last_time_s = 0.;
    std::size_t samples = 0;
  };

  CaptureResult finish(CaptureResult result) {
    capture_ = {};
    return result;
  }

  UpdateResult invalid_update(const char *error) {
    reset_perturbation();
    return {{},
            error,
            capture_active() ? finish(CaptureResult::InvalidSample)
                             : CaptureResult::Pending};
  }

  void reset_perturbation() {
    torque_x_before_nm_ = Unavailable;
    perturbation_.reset();
  }

  CaptureResult collect(const WrenchSample &sample, double foot_pitch_rad) {
    constexpr double capture_duration_s = 1.;
    constexpr double max_read_gap_s = 0.1;
    constexpr double flat_tolerance_rad = 0.01;
    constexpr double gravity_m_s2 = 9.81;
    constexpr double minimum_load_n = 1.;

    if (capture_.mode == Capture::Mass && !has_empty_tare_)
      return finish(CaptureResult::NeedsEmptyTare);
    if (capture_needs_flat_plate() &&
        (!std::isfinite(foot_pitch_rad) ||
         std::abs(foot_pitch_rad) > flat_tolerance_rad))
      return finish(CaptureResult::PlateNotFlat);

    if (capture_.samples == 0) {
      capture_.first_time_s = sample.sample_time_s;
    } else {
      const double advance_s = sample.sample_time_s - capture_.last_time_s;
      if (advance_s < 0. || advance_s > max_read_gap_s)
        return finish(CaptureResult::InvalidSample);
      if (advance_s == 0.)
        return CaptureResult::Pending;
    }
    capture_.last_time_s = sample.sample_time_s;
    const double count = static_cast<double>(++capture_.samples);
    for (std::size_t i = 0; i < sample.wrench.force.size(); ++i) {
      capture_.mean.force[i] +=
          (sample.wrench.force[i] - capture_.mean.force[i]) / count;
      capture_.mean.torque[i] +=
          (sample.wrench.torque[i] - capture_.mean.torque[i]) / count;
    }
    if (sample.sample_time_s - capture_.first_time_s + TimestampToleranceS <
        capture_duration_s)
      return CaptureResult::Pending;
    if (!finite(capture_.mean))
      return finish(CaptureResult::InvalidSample);

    if (capture_.mode == Capture::Mass) {
      // The sensor can report the plate reaction or the applied vertical load.
      const double load_n =
          std::abs(capture_.mean.force[2] - empty_tare_.force[2]);
      if (!std::isfinite(load_n) || load_n < minimum_load_n)
        return finish(CaptureResult::NoLoad);
      subject_mass_kg_ = load_n / gravity_m_s2;
    } else {
      offset_ = capture_.mean;
      if (capture_.mode == Capture::EmptyTare) {
        empty_tare_ = offset_;
        has_empty_tare_ = true;
        subject_mass_kg_ = 0.;
      }
    }
    return finish(CaptureResult::Success);
  }

  void clear_tare() {
    empty_tare_ = {};
    offset_ = {};
    has_empty_tare_ = false;
    subject_mass_kg_ = 0.;
  }

  WrenchSample compute_wrench(const Inputs &inputs, double read_time_s) const {
    Wrench left = inputs.left.wrench;
    Wrench right = inputs.right.wrench;
    if (configuration_.custom_transformation)
      wrench_transform::custom_transformation(left, right, read_time_s);

    if (configuration_.matrices.enabled) {
      wrench_transform::apply_matrix_transform(
          left, configuration_.matrices.for_plate(false));
      wrench_transform::apply_matrix_transform(
          right, configuration_.matrices.for_plate(true));
    }
    if (configuration_.scaling) {
      wrench_transform::apply_gain(left, configuration_.gain_for_plate(false));
      wrench_transform::apply_gain(right, configuration_.gain_for_plate(true));
    }

    WrenchSample output;
    wrench_transform::plate_to_ankle(output.wrench, left, right,
                                     configuration_.left.ankle_to_origin,
                                     configuration_.right.ankle_to_origin);
    output.sample_time_s = read_time_s;
    output.valid = true;
    return output;
  }

  static constexpr unsigned MaxInvalidPlateCycles = 5;
  unsigned invalid_plate_cycles_ = 0;
  WrenchSample last_output_;
  Configuration configuration_;
  TorquePerturbation perturbation_;
  double torque_x_before_nm_ = Unavailable;
  CaptureWindow capture_;
  Wrench empty_tare_{};
  Wrench offset_{};
  double subject_mass_kg_ = 0.;
  bool has_empty_tare_ = false;
  bool configured_ = false;
  bool active_ = false;
};
} // namespace riser_wrench_aggregation::logic
