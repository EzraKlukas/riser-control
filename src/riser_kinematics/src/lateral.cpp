#include "riser_kinematics/lateral.hpp"
#include <algorithm>
#include <cmath>
#include <sstream>

namespace riser_kinematics {
Error LateralCoupling::configure(double gain, Domain domain) noexcept {
  gain_ = 0.;
  if (!std::isfinite(gain) || gain <= 0. || !std::isfinite(domain.lower) ||
      !std::isfinite(domain.upper) || domain.lower >= 0. || domain.upper <= 0.)
    return Error::InvalidConfiguration;
  gain_ = gain;
  domain_ = domain;
  return Error::None;
}

Error LateralCoupling::configure(const std::string &anthropometry,
                                 Domain domain) {
  gain_ = 0.;
  std::istringstream input(anthropometry);
  double height, com, leg, leg_com, leg_mass, pelvis_mass, torso_mass;
  if (!(input >> height >> com >> leg >> leg_com >> leg_mass >> pelvis_mass >>
        torso_mass) ||
      !(input >> std::ws).eof() || height <= 0. || com <= 0. || com > 1. ||
      leg <= 0. || leg > 1. || leg_com <= 0. || leg_com > leg ||
      leg_mass <= 0. || pelvis_mass <= 0. || torso_mass <= 0. ||
      std::abs(2. * leg_mass + pelvis_mass + torso_mass - 1.) > 1e-6)
    return Error::InvalidConfiguration;
  // Qiao (B1), (B7), (B8) with ankle spacing equal to hip spacing:
  // pelvis angle is zero, both displacements equal leg_length * sin(leg_angle).
  // Total mass cancels when the segment masses are given as fractions.
  const double com_slope =
      com / (2. * leg_mass * leg_com + (pelvis_mass + torso_mass) * leg);
  if (!std::isfinite(com_slope) ||
      std::max(std::abs(domain.lower), std::abs(domain.upper)) * com_slope > 1.)
    return Error::InvalidConfiguration;
  return configure(height * leg * com_slope, domain);
}

Error LateralCoupling::forward(double angle, double rate,
                               SlideState &slides) const noexcept {
  if (gain_ == 0.)
    return Error::NotConfigured;
  if (!std::isfinite(angle) || !std::isfinite(rate))
    return Error::NonfiniteInput;
  if (angle < domain_.lower || angle > domain_.upper)
    return Error::OutsideDomain;
  const double position = gain_ * angle, velocity = gain_ * rate; // That's it!
  if (!std::isfinite(position) || !std::isfinite(velocity))
    return Error::NonfiniteInput;
  slides = {{position, position}, {velocity, velocity}};
  return Error::None;
}

Error LateralCoupling::inverse(const SlideState &slides,
                               MlState &ml) const noexcept {
  if (gain_ == 0.)
    return Error::NotConfigured;
  // even when the model gets more complex structure is solid.
  const MlState result{
      (slides.position[0] * .5 + slides.position[1] * .5) / gain_,
      (slides.velocity[0] * .5 + slides.velocity[1] * .5) / gain_,
      slides.position[0] - slides.position[1]}; // if sep too large, error.
  if (!std::isfinite(result.position) || !std::isfinite(result.velocity) ||
      !std::isfinite(result.separation_m))
    return Error::NonfiniteInput;
  ml = result;
  return Error::None;
}
} // namespace riser_kinematics
