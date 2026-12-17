#pragma once
#include "husky_state_lattice_planner/footprint.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <vector>

namespace husky_lattice {
struct Settings {
  int yaw_bins{32};
  double short_step{0.075}, straight_step{0.150}, long_step{0.300};
  double minimum_turn_radius{0.45};
  double intermediate_turn_radius{0.65};
  double wide_turn_radius{0.95};
  double collision_step{0.025};
  double goal_xy_tolerance{0.055};
  double goal_yaw_tolerance{0.05};
  double goal_connection_max_length{0.50};
  double goal_connection_max_yaw{0.80};
  double goal_connection_xy_fit{0.020};
  double reverse_penalty{1.25};
  double curve_penalty{1.08};
  double direction_change_cost{0.15};
  double max_time_sec{5.0};
  std::size_t max_expansions{120000}, max_search_records{450000};
  std::size_t path_sample_hard_limit{200000};
  bool allow_reverse{true};
  void validate() const {
    const auto pos=[](double x){return std::isfinite(x) && x>0;};
    if (yaw_bins<8 || yaw_bins>128 || yaw_bins%8 ||
        !pos(short_step) || !pos(straight_step) || !pos(long_step) ||
        !(short_step<=straight_step && straight_step<=long_step) ||
        !pos(minimum_turn_radius) || !pos(intermediate_turn_radius) ||
        !pos(wide_turn_radius) || minimum_turn_radius>intermediate_turn_radius ||
        intermediate_turn_radius>wide_turn_radius ||
        !pos(collision_step) || collision_step>0.1 ||
        !pos(goal_xy_tolerance) || goal_xy_tolerance>0.075 ||
        !pos(goal_yaw_tolerance) || goal_yaw_tolerance>0.15 ||
        !pos(goal_connection_max_length) || goal_connection_max_length>2.0 ||
        !pos(goal_connection_max_yaw) || goal_connection_max_yaw>PI ||
        !pos(goal_connection_xy_fit) || goal_connection_xy_fit>goal_xy_tolerance ||
        !std::isfinite(reverse_penalty) || reverse_penalty<1.0 ||
        !std::isfinite(curve_penalty) || curve_penalty<1.0 ||
        !std::isfinite(direction_change_cost) || direction_change_cost<0 ||
        !pos(max_time_sec) || !max_expansions || !max_search_records ||
        path_sample_hard_limit<2)
      throw std::invalid_argument("invalid lattice parameters");
  }
};
struct Primitive {
  double signed_length{0.0}; // sign indicates forward or reverse
  double heading_change{0.0};
  bool curved() const { return std::abs(heading_change)>1e-12; }
  int gear() const { return signed_length>=0 ? 1 : -1; }
};
inline Pose propagate(const Pose & start,const Primitive & m,double t=1.0) {
  const double d=m.signed_length*t,theta=m.heading_change*t;
  if (std::abs(theta)<1e-10)
    return {start.x+d*std::cos(start.yaw),start.y+d*std::sin(start.yaw),wrap(start.yaw+theta)};
  const double r=d/theta;
  return {start.x+r*(std::sin(start.yaw+theta)-std::sin(start.yaw)),
          start.y-r*(std::cos(start.yaw+theta)-std::cos(start.yaw)),
          wrap(start.yaw+theta)};
}
inline double footprint_radius(const Rectangle & r) {
  return std::hypot(std::max(r.front,r.rear)+r.padding,r.half_width+r.padding);
}
inline int samples_for(const Rectangle & r,const Settings & settings,const Primitive & m) {
  const double bound=std::abs(m.signed_length)+footprint_radius(r)*std::abs(m.heading_change);
  return std::max(1,static_cast<int>(std::ceil(bound/settings.collision_step)));
}
inline bool motion_clear(const Grid & g,const Rectangle & r,const Settings & settings,
                         const Pose & from,const Primitive & m,
                         const std::function<bool()> & expired={}) {
  if (!std::isfinite(m.signed_length) || !std::isfinite(m.heading_change) ||
      std::abs(m.signed_length)<1e-9) return false; // no stationary turns, ever
  const int samples=samples_for(r,settings,m);
  // The swept body lies at most half a per-sample motion bound away from its
  // nearest tested pose. Enlarge the footprint by that amount to conservatively
  // cover the continuous motion between samples, even through a curved turn.
  const double sweep_bound=std::abs(m.signed_length)+footprint_radius(r)*std::abs(m.heading_change);
  const double margin=0.5*sweep_bound/samples+1e-8;
  for(int i=0;i<=samples;++i) {
    if (expired && expired()) return false;
    if (!footprint_clear(g,r,propagate(from,m,static_cast<double>(i)/samples),margin)) return false;
  }
  return true;
}
inline std::vector<Primitive> make_primitives(const Settings & c) {
  c.validate();
  std::vector<Primitive> motions;
  const double bin_angle=TAU/c.yaw_bins;
  for (int gear : {1,-1}) {
    if (gear<0 && !c.allow_reverse) continue;
    for (const double d : {c.short_step,c.straight_step,c.long_step})
      motions.push_back({gear*d,0.0});
    for (const double r : {c.minimum_turn_radius,c.intermediate_turn_radius,c.wide_turn_radius}) {
      for (const int bins : {1,2}) {
        for (const int side : {-1,1}) {
          const double dyaw=side*bins*bin_angle;
          motions.push_back({gear*r*std::abs(dyaw),dyaw});
        }
      }
    }
  }
  return motions;
}

// Only an actually drivable straight or constant-curvature arc can attach a
// lattice state to the requested goal. No synthetic chord, yaw jump or turn in place.
inline std::vector<Primitive> goal_connection_candidates(
    const Pose & from,const Pose & goal,const Settings & c) {
  std::vector<Primitive> out;
  const double dx=goal.x-from.x,dy=goal.y-from.y;
  const double forward=std::cos(from.yaw)*dx+std::sin(from.yaw)*dy;
  const double sideways=-std::sin(from.yaw)*dx+std::cos(from.yaw)*dy;
  const double yaw_error=wrap(goal.yaw-from.yaw);
  const double distance=std::hypot(dx,dy);
  if (distance<1e-5 || distance>c.goal_connection_max_length) return out;
  if (std::abs(yaw_error)<=c.goal_yaw_tolerance &&
      std::abs(sideways)<=c.goal_connection_xy_fit) {
    if (forward>=0 || c.allow_reverse) out.push_back({forward,0.0});
  }
  if (std::abs(yaw_error)<1e-4 || std::abs(yaw_error)>c.goal_connection_max_yaw) return out;
  const double denominator=1.0-std::cos(yaw_error);
  if (std::abs(denominator)<1e-8) return out;
  const double signed_radius=sideways/denominator;
  const double signed_length=signed_radius*yaw_error;
  if (std::abs(signed_radius)<c.minimum_turn_radius ||
      std::abs(signed_length)<1e-5 ||
      std::abs(signed_length)>c.goal_connection_max_length ||
      (signed_length<0 && !c.allow_reverse)) return out;
  const Primitive arc{signed_length,yaw_error};
  const Pose end=propagate(from,arc);
  if (std::hypot(end.x-goal.x,end.y-goal.y)<=c.goal_connection_xy_fit &&
      std::abs(wrap(end.yaw-goal.yaw))<=1e-6) out.push_back(arc);
  return out;
}
} // namespace husky_lattice
