#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

namespace riser_hardware {
class ForcePlate {
public:
  using Channels = std::array<double, 6>;
  static constexpr std::array<const char *, 6> fields{
      "force.x", "force.y", "force.z", "torque.x", "torque.y", "torque.z"};

  explicit ForcePlate(const char *name) : name(name) {}

  bool configure(const std::string &calibration) {
    std::istringstream input(calibration);
    const auto read_number = [&](double &value) {
      return (input >> value) && std::isfinite(value);
    };
    for (auto &row : matrix_)
      for (double &value : row)
        if (!read_number(value))
          return false;
    for (double &scale : uv_per_v_per_volt_) {
      double gain_times_excitation;
      if (!read_number(gain_times_excitation) || gain_times_excitation <= 0.)
        return false;
      scale = 1e6 / gain_times_excitation;
      if (!std::isfinite(scale))
        return false;
    }
    for (double &value : surface_to_origin_m_)
      if (!read_number(value))
        return false;
    return (input >> std::ws).eof();
  }

  void clear() {
    wrench_.fill(NAN);
    valid = 0.;
  }

  void read(const Channels &volts) {
    if (!all_finite(volts)) {
      clear();
      return;
    }
    Channels bridge{};
    for (size_t i = 0; i < bridge.size(); ++i)
      bridge[i] = volts[i] * uv_per_v_per_volt_[i];
    Channels wrench{};
    for (size_t row = 0; row < wrench.size(); ++row)
      for (size_t col = 0; col < bridge.size(); ++col)
        wrench[row] += matrix_[row][col] * bridge[col];

    // Move the moment from the transducer origin to the surface center.
    const auto &[x, y, z] = surface_to_origin_m_;
    wrench[3] += y * wrench[2] - z * wrench[1];
    wrench[4] += z * wrench[0] - x * wrench[2];
    wrench[5] += x * wrench[1] - y * wrench[0];
    if (!all_finite(wrench)) {
      clear();
      return;
    }
    wrench_ = wrench;
    valid = 1.;
  }

  template <class Binding> void export_states(std::vector<Binding> &states) {
    for (size_t i = 0; i < fields.size(); ++i)
      states.emplace_back(name, fields[i], &wrench_[i]);
    states.emplace_back(name, "live_mask", &live_mask_);
    states.emplace_back(name, "valid", &valid);
  }

  const std::string name;
  double valid = 0.;

private:
  static bool all_finite(const Channels &sample) {
    return std::all_of(sample.begin(), sample.end(),
                       [](double value) { return std::isfinite(value); });
  }

  std::array<Channels, 6> matrix_{};
  Channels uv_per_v_per_volt_{};
  std::array<double, 3> surface_to_origin_m_{};
  Channels wrench_{NAN, NAN, NAN, NAN, NAN, NAN};
  double live_mask_ = 0b111111;
};
} // namespace riser_hardware
