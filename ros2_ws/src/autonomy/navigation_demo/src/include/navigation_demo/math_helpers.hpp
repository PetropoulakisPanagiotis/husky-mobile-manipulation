#ifndef NAVIGATION_DEMO__MATH_HELPERS_HPP_
#define NAVIGATION_DEMO__MATH_HELPERS_HPP_

#include <algorithm>
#include <cmath>
#include <optional>

#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "navigation_demo/math_constants.hpp"

namespace navigation_demo::math {

    struct RollPitchYaw {
        double roll{0.0};
        double pitch{0.0};
        double yaw{0.0};
    };

    [[nodiscard]] inline bool pose_has_finite_position(const geometry_msgs::msg::Pose & pose){
        return std::isfinite(pose.position.x) &&
               std::isfinite(pose.position.y) &&
               std::isfinite(pose.position.z);
    }

    [[nodiscard]] inline bool planar_twist_has_finite_components(const geometry_msgs::msg::Twist & twist){
        return std::isfinite(twist.linear.x) &&
               std::isfinite(twist.linear.y) &&
               std::isfinite(twist.angular.z);
    }

    [[nodiscard]] inline bool quaternion_has_finite_components(const geometry_msgs::msg::Quaternion & quaternion){
        return std::isfinite(quaternion.x) &&
               std::isfinite(quaternion.y) &&
               std::isfinite(quaternion.z) &&
               std::isfinite(quaternion.w);
    }

    [[nodiscard]] inline double quaternion_norm_squared(const geometry_msgs::msg::Quaternion & quaternion){
        return quaternion.x * quaternion.x + quaternion.y * quaternion.y +
               quaternion.z * quaternion.z + quaternion.w * quaternion.w;
    }

    // Returns roll, pitch, and yaw after normalizing the input quaternion //
    // Degenerate or non-finite quaternions are rejected                   //
    [[nodiscard]] inline std::optional<RollPitchYaw> normalized_roll_pitch_yaw( const geometry_msgs::msg::Quaternion & quaternion) {
        if (!quaternion_has_finite_components(quaternion))
            return std::nullopt;

        const double norm_squared = quaternion_norm_squared(quaternion);
        if (!std::isfinite(norm_squared) || norm_squared < math_constants::kMinimumValidQuaternionNormSquared)
            return std::nullopt;

        const double inverse_norm = 1.0 / std::sqrt(norm_squared);

        // Normalize //
        const double x = quaternion.x * inverse_norm;
        const double y = quaternion.y * inverse_norm;
        const double z = quaternion.z * inverse_norm;
        const double w = quaternion.w * inverse_norm;

        const double sin_roll = 2.0 * (w * x + y * z);
        const double cos_roll = 1.0 - 2.0 * (x * x + y * y);
        const double roll = std::atan2(sin_roll, cos_roll);

        const double sin_pitch_unclamped = 2.0 * (w * y - z * x);
        const double sin_pitch = std::clamp(sin_pitch_unclamped, -1.0, 1.0);
        const double pitch = std::asin(sin_pitch);

        const double sin_yaw = 2.0 * (w * z + x * y);
        const double cos_yaw = 1.0 - 2.0 * (y * y + z * z);
        const double yaw = std::atan2(sin_yaw, cos_yaw);

        if (!std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(yaw))
            return std::nullopt;

        return RollPitchYaw{roll, pitch, yaw};
    }

    // Extracts yaw only when the quaternion represents a sufficiently planar    //
    // orientation. This prevents a 3D orientation from being silently flattened //
    // into an SE(2) heading                                                     //
    [[nodiscard]] inline std::optional<double> planar_quaternion_yaw(
    const geometry_msgs::msg::Quaternion & quaternion, double planar_tolerance_rad = math_constants::kPlanarOrientationToleranceRad){
        if (!std::isfinite(planar_tolerance_rad) || planar_tolerance_rad < 0.0)
            return std::nullopt;

        const auto rpy = normalized_roll_pitch_yaw(quaternion);
        if (!rpy.has_value())
            return std::nullopt;

        if (
            std::abs(rpy->roll) > planar_tolerance_rad ||
            std::abs(rpy->pitch) > planar_tolerance_rad
        )
            return std::nullopt;
        else
            return rpy->yaw;
    }

    // Wraps an angle to the principal interval [-pi, pi] //
    [[nodiscard]] inline double normalize_angle_radians(double angle){
        return std::remainder(angle, math_constants::kTwoPi);
    }

    // Signed shortest rotation from `from` to `to`, in [-pi, pi] for finite //
    // inputs. Positive values rotate counter-clockwise                      //
    [[nodiscard]] inline double shortest_angular_difference(double from, double to){
        return normalize_angle_radians(to - from);
    }

    // Smallest unsigned angular separation in radians, in [0, pi] for finite inputs //
    [[nodiscard]] inline double absolute_angular_difference(double first, double second){
        return std::abs(shortest_angular_difference(first, second));
    }

}  // namespace navigation_demo::math

#endif  // NAVIGATION_DEMO__MATH_HELPERS_HPP_
