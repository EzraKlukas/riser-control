#pragma once
#include "g5_axis.hpp"
#include <riser_kinematics/lateral.hpp>

namespace riser_hardware {
struct LateralPair {
  // Positive real encoder travel and positive ML both point right to left.
  std::array<G5Axis *, 2> axes{}; // torso, hip
  riser_kinematics::LateralCoupling mapping;
  double lower = 0., upper = 0., rate = 0., max_separation = 0.;
  double position = 0., velocity = 0., valid = 0., separation_limit = 0.;
  double reverse = 0., forward = 0., command = 0.;

  void read() {
    using namespace riser_kinematics;
    valid = separation_limit = 0.;
    SlideState slides;
    reverse = forward = 0.;
    for (std::size_t i = 0; i < axes.size(); ++i) {
      const auto &axis = *axes[i];
      if (axis.ready_ < 1. || !std::isfinite(axis.calibration_midpoint) ||
          !valid_scale(axis.calibration_half_travel))
        return;
      slides.position[i] = axis.position_ - axis.calibration_midpoint;
      slides.velocity[i] = axis.velocity_;
      reverse = reverse || axis.reverse_limit_ ||
                slides.position[i] <= -axis.calibration_half_travel;
      forward = forward || axis.forward_limit_ ||
                slides.position[i] >= axis.calibration_half_travel;
    }
    MlState ml;
    if (mapping.inverse(slides, ml) != Error::None)
      return;
    position = ml.position;
    velocity = ml.velocity;
    reverse = reverse || position <= lower;
    forward = forward || position >= upper;
    valid = 1.;
    separation_limit = std::abs(ml.separation_m) >= max_separation;
  }

  void stage(double speed_limit) {
    const bool ready = axes[0]->ready_ == 2. && axes[1]->ready_ == 2.;
    double speed = 0.;
    if (valid && ready && std::isfinite(command) &&
        !(command < 0. && reverse) && !(command > 0. && forward)) {
      speed = std::clamp(mapping.gain() * std::clamp(command, -rate, rate),
                         -speed_limit, speed_limit);
    }
    for (auto *axis : axes)
      axis->command_ = speed;
  }
};
} // namespace riser_hardware
