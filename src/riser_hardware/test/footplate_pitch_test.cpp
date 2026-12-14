#include "../src/pitch_transmission.hpp"
#include <cmath>

int main() {
  using namespace riser_kinematics;
  constexpr Domain raw_limits{-0.45, 0.20};
  constexpr double midpoint = 0.05;
  Axis cad;
  if (cad.configure(canonical_geometry()[FootPitch], raw_limits) != Error::None)
    return 1;

  riser_hardware::PitchTransmission pitch;
  if (!pitch.configure(FootPitch, raw_limits, 0.2, 2., 0.,
                       kFootPitchMechanismSign, 1.))
    return 2;
  pitch.establish_reference(midpoint, 0.06);
  for (const double sign : {1., -1.}) {
    const auto raw = cad.forward(-sign * 0.01, -sign * 0.08);
    if (!raw)
      return 3;
    pitch.read(true, midpoint + raw.position, raw.velocity);
    if (pitch.valid != 1 || std::abs(pitch.position - sign * 0.01) > 1e-9 ||
        std::abs(pitch.velocity - sign * 0.08) > 1e-9)
      return 4;

    pitch.velocity_command = sign * 0.08;
    pitch.position_command = sign * 0.01;
    const double velocity = pitch.carriage_command(false, midpoint, 1.);
    const double position = pitch.carriage_command(true, midpoint, 1.);
    if (velocity * sign <= 0 || position * sign <= 0 ||
        std::abs(velocity - raw.velocity) > 1e-9 ||
        std::abs(position - 2 * raw.position) > 1e-9)
      return 5;
  }
  pitch.read(true, midpoint, 0.);
  pitch.velocity_command = 1.;
  const double angular_limited = std::abs(pitch.jacobian) * 0.2;
  if (std::abs(std::abs(pitch.carriage_command(false, midpoint, 1.)) -
               angular_limited) > 1e-9)
    return 8;
  const double carriage_cap = angular_limited / 2;
  if (std::abs(pitch.carriage_command(false, midpoint, carriage_cap)) !=
      carriage_cap)
    return 9;

  pitch.read(true, midpoint, 0., 0., 1.);
  if (pitch.forward_limit != 1 || pitch.reverse_limit != 0)
    return 6;
  pitch.read(true, midpoint, 0., 1., 0.);
  if (pitch.forward_limit != 0 || pitch.reverse_limit != 1)
    return 7;

  constexpr double frame_neutral = 0.001003136473;
  constexpr Domain frame_limits{-0.23006989930207766, 0.216348932826856};
  const Domain frame_cad_limits{frame_limits.lower + frame_neutral,
                               frame_limits.upper + frame_neutral};
  if (cad.configure(canonical_geometry()[FramePitch], frame_cad_limits) != Error::None)
    return 10;
  const auto neutral_sample = cad.forward(frame_neutral);
  const auto frame_sample = cad.forward(frame_neutral + 0.03, 0.04);
  if (!neutral_sample || !frame_sample)
    return 11;
  for (const double encoder_sign : {-1., 1.}) {
    if (!pitch.configure(FramePitch, frame_limits, 0.1, 2., frame_neutral, 1.,
                         encoder_sign))
      return 12;
    pitch.establish_reference(midpoint, 0.332);
    const double stroke = encoder_sign * (frame_sample.position - neutral_sample.position);
    const double stroke_rate = encoder_sign * frame_sample.velocity;
    pitch.read(true, midpoint + stroke, stroke_rate, 1., 0.);
    pitch.velocity_command = 0.04;
    pitch.position_command = 0.03;
    if (pitch.valid != 1. || std::abs(pitch.position - 0.03) > 1e-9 ||
        std::abs(pitch.velocity - 0.04) > 1e-9 ||
        std::abs(pitch.carriage_command(false, midpoint, 1.) - stroke_rate) > 1e-9 ||
        std::abs(pitch.carriage_command(true, midpoint, 1.) - 2. * stroke) > 1e-9 ||
        pitch.forward_limit != (stroke_rate < 0.))
      return 13;
  }
}
