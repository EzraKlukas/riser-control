#pragma once
#include "riser_kinematics/mapping.hpp"
#include <string>

namespace riser_kinematics {
// Physical slide coordinates (metres), BEFORE the -1 actuator-stroke ratios.
// This -1 actuator stroke ratio only occurs in Gazebo, should be +1 in real.
struct SlideState {
  std::array<double, 2> position{}, velocity{}; // torso, hip
};
struct MlState {
  double position = 0., velocity = 0.; // rad, rad/s
  double separation_m = 0.; // Torso minus hip in the common lateral frame.
};
class LateralCoupling {
public:
  // is it really that simple?
  Error configure(double metres_per_rad, Domain angle_domain) noexcept;
  // Height in metres, then CoM height, leg length and leg CoM-from-ankle
  // as fractions of height, then single-leg, pelvis and torso mass fractions.
  Error configure(const std::string &anthropometry, Domain angle_domain);
  Error forward(double angle, double rate, SlideState &slides) const noexcept;
  Error inverse(const SlideState &slides, MlState &ml) const noexcept;
  double gain() const noexcept { return gain_; }

private:
  double gain_ = 0.;
  Domain domain_{};
};
} // namespace riser_kinematics
