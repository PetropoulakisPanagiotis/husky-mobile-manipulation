#ifndef NAVIGATION_DEMO__MATH_CONSTANTS_HPP_
#define NAVIGATION_DEMO__MATH_CONSTANTS_HPP_

namespace navigation_demo::math_constants
{

inline constexpr double kPi = 3.14159265359;
inline constexpr double kTwoPi = 2.0 * kPi;

// Quaternion validation tolerances //
inline constexpr double kMinimumValidQuaternionNormSquared = 1.0e-12;
inline constexpr double kQuaternionUnitNormTolerance = 1.0e-3;

// This stack executes planar SE(2) navigation.                    //
// Small roll/pitch numerical or calibration residuals are allowed //
inline constexpr double kPlanarOrientationToleranceRad = 0.0872665; // 5 deg

}  // namespace navigation_demo::math_constants

#endif  // NAVIGATION_DEMO__MATH_CONSTANTS_HPP_
