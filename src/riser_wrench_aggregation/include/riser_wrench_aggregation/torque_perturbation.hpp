#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace riser_wrench_aggregation::logic {

struct PerturbationParameters {
  double multisine_peak_nm = 0.;
  double multisine_low_hz = 0.2;
  double multisine_high_hz = 2.;
  double csv_sample_period_s = 0.001;
  std::vector<double> csv;
};

struct PerturbationConfiguration {
  double multisine_peak_nm = 0.;
  double csv_sample_period_s = 0.001;
  std::array<double, 5> frequencies_hz{};
  std::shared_ptr<const std::vector<double>> csv;
};

class TorquePerturbation {
public:
  static const char *prepare(
      const PerturbationParameters &parameters, PerturbationConfiguration &next,
      std::shared_ptr<const std::vector<double>> csv) {
    if (!std::isfinite(parameters.multisine_peak_nm) ||
        parameters.multisine_peak_nm < 0. ||
        !std::isfinite(parameters.multisine_low_hz) ||
        !std::isfinite(parameters.multisine_high_hz) ||
        parameters.multisine_low_hz <= 0. ||
        parameters.multisine_high_hz <= parameters.multisine_low_hz)
      return "Multisine requires a nonnegative finite peak and 0 < low_hz < "
             "high_hz";
    if (!std::isfinite(parameters.csv_sample_period_s) ||
        parameters.csv_sample_period_s <= 0.)
      return "CSV sample period must be positive and finite";

    if (csv) {
      if (csv->size() < 2 ||
          !std::isfinite((csv->size() - 1) *
                         parameters.csv_sample_period_s) ||
          csv->front() != 0. || csv->back() != 0. ||
          !std::all_of(csv->begin(), csv->end(),
                       [](double v) { return std::isfinite(v); }))
        return "CSV requires finite samples, a finite duration and zero "
               "endpoints";
    }
    next.multisine_peak_nm = parameters.multisine_peak_nm;
    next.csv_sample_period_s = parameters.csv_sample_period_s;
    for (std::size_t i = 0; i < next.frequencies_hz.size(); ++i) {
      const double fraction =
          static_cast<double>(i) / (next.frequencies_hz.size() - 1);
      next.frequencies_hz[i] = parameters.multisine_low_hz +
                           fraction * (parameters.multisine_high_hz -
                                       parameters.multisine_low_hz);
    }
    next.csv = std::move(csv);
    return nullptr;
  }

  static const char *prepare(PerturbationParameters parameters,
                             PerturbationConfiguration &next) {
    auto csv = parameters.csv.empty()
                   ? nullptr
                   : std::make_shared<const std::vector<double>>(
                         std::move(parameters.csv));
    return prepare(parameters, next, std::move(csv));
  }

  const char *configure(PerturbationParameters parameters) {
    PerturbationConfiguration next;
    if (const auto *error = prepare(std::move(parameters), next))
      return error;
    apply(next);
    reset();
    return nullptr;
  }

  void apply(PerturbationConfiguration &next) {
    if (settings_.csv != next.csv ||
        settings_.csv_sample_period_s != next.csv_sample_period_s)
      csv_start_.reset();
    if (settings_.frequencies_hz != next.frequencies_hz ||
        (settings_.multisine_peak_nm == 0.) != (next.multisine_peak_nm == 0.)) {
      gain_ = multisine_time_s_ = 0.;
    }
    // Transfer old CSV ownership back to the slot for non-RT reclamation.
    std::swap(settings_, next);
  }

  bool csv_configured() const { return static_cast<bool>(settings_.csv); }
  bool multisine_configured() const { return settings_.multisine_peak_nm > 0.; }

  void reset() {
    last_read_.reset();
    csv_start_.reset();
    multisine_time_s_ = 0.;
    gain_ = 0.;
  }

  bool csv_playing() const { return csv_start_.has_value(); }

  double update(double read_time_s, bool multisine_enabled, bool start_csv) {
    if (last_read_ && read_time_s < *last_read_)
      reset();
    const double dt_s = last_read_ ? read_time_s - *last_read_ : 0.;
    last_read_ = read_time_s;

    if (start_csv && csv_configured() && !csv_playing())
      csv_start_ = read_time_s;
    return multisine(dt_s, multisine_enabled) + csv_at(read_time_s);
  }

private:
  double multisine(double dt_s, bool enabled) {
    if (settings_.multisine_peak_nm == 0. || (!enabled && gain_ == 0.))
      return 0.;

    constexpr double ramp_s = 0.5;
    constexpr double two_pi = 6.283185307179586;
    gain_ = std::clamp(gain_ + (enabled ? dt_s : -dt_s) / ramp_s, 0., 1.);
    if (gain_ == 0.) {
      multisine_time_s_ = 0.;
      return 0.;
    }

    multisine_time_s_ += dt_s;
    double sum = 0.;
    for (double hz : settings_.frequencies_hz)
      sum += std::sin(two_pi * hz * multisine_time_s_);
    return gain_ * (sum / settings_.frequencies_hz.size()) *
           settings_.multisine_peak_nm;
  }

  double csv_at(double time_s) {
    if (!csv_start_)
      return 0.;
    const double index = (time_s - *csv_start_) / settings_.csv_sample_period_s;
    const auto &csv = *settings_.csv;
    if (index >= csv.size() - 1) {
      csv_start_.reset();
      return 0.;
    }

    const auto sample = static_cast<std::size_t>(index);
    const double fraction = index - sample;
    return (1. - fraction) * csv[sample] + fraction * csv[sample + 1];
  }

  PerturbationConfiguration settings_;
  std::optional<double> last_read_;
  std::optional<double> csv_start_;
  double multisine_time_s_ = 0.;
  double gain_ = 0.;
};

} // namespace riser_wrench_aggregation::logic
