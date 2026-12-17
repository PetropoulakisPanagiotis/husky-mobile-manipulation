#pragma once

#include <cmath>
#include <cstdint>
#include <random>
#include <stdexcept>

namespace hsky_mujoco::lidar
{
// One random stream per sensor and acquisition timestamp, not per publish attempt.
// This keeps repeatable acquisitions independent of DDS/realtime-publisher drops.
class RangeNoise
{
public:
  RangeNoise(double sigma, std::uint32_t seed, std::uint32_t sensor_id)
  : sigma_(sigma), seed_(seed), sensor_id_(sensor_id)
  {
    if (!std::isfinite(sigma) || sigma < 0.) {
      throw std::invalid_argument("range-noise sigma must be finite and nonnegative");
    }
  }

  void begin_scan(std::uint64_t stamp_ns)
  {
    if (sigma_ == 0.) {
      return;
    }
    std::seed_seq sequence{seed_, sensor_id_, static_cast<std::uint32_t>(stamp_ns),
      static_cast<std::uint32_t>(stamp_ns >> 32)};
    generator_.seed(sequence);
    normal_.reset();
  }

  double apply(double distance, double minimum, double maximum)
  {
    // Draw once per beam (even a missed beam) so a different hit mask cannot
    // shift the noise stream for the remaining beams. Never perturb a miss.
    const double perturbation = sigma_ == 0. ? 0. : sigma_ * normal_(generator_);
    if (!std::isfinite(distance) || distance < minimum || distance >= maximum) {
      return -1.;
    }
    const double measured = distance + perturbation;
    // Reject, rather than invent a hit at a range boundary.
    return std::isfinite(measured) && measured >= minimum && measured < maximum ? measured : -1.;
  }

private:
  double sigma_;
  std::uint32_t seed_, sensor_id_;
  std::mt19937 generator_;
  std::normal_distribution<double> normal_{0., 1.};
};
}  // namespace hsky_mujoco::lidar
