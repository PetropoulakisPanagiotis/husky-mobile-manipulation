#pragma once
#include "husky_state_lattice_planner/grid.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace husky_lattice {
// Exact separating-axis intersection test between the (possibly asymmetric)
// oriented robot rectangle and the axis-aligned square occupied by one grid cell.
// Robot and square are represented in the grid frame, in cell units.
inline bool rectangle_intersects_cell(
    double center_x, double center_y, double half_long, double half_lat,
    double cosine, double sine, int ix, int iy) {
  const double dx=(static_cast<double>(ix)+0.5)-center_x;
  const double dy=(static_cast<double>(iy)+0.5)-center_y;
  const double ux=cosine, uy=sine, vx=-sine, vy=cosine;
  constexpr double eps=1e-12; // touching is treated as collision
  const double cell_half=0.5;
  // Grid frame x and y axes.
  if (std::abs(dx)>half_long*std::abs(ux)+half_lat*std::abs(vx)+cell_half+eps) return false;
  if (std::abs(dy)>half_long*std::abs(uy)+half_lat*std::abs(vy)+cell_half+eps) return false;
  // Robot frame longitudinal and lateral axes.
  if (std::abs(dx*ux+dy*uy)>half_long+cell_half*(std::abs(ux)+std::abs(uy))+eps) return false;
  if (std::abs(dx*vx+dy*vy)>half_lat+cell_half*(std::abs(vx)+std::abs(vy))+eps) return false;
  return true;
}

// Optional diagnostic for the first map cell intersecting a blocked footprint.
// World coordinates refer to the CENTER of that grid cell.
struct FootprintBlockage {
  const char * reason{nullptr};
  int ix{0}, iy{0}, occupancy{0};
  double world_x{0.0}, world_y{0.0};
};

inline bool footprint_clear(const Grid & grid,const Rectangle & rect,const Pose & pose,
                            double additional_margin=0.0,
                            FootprintBlockage * blockage=nullptr) {
  if (!grid.valid() || !rect.valid() || !std::isfinite(pose.x) ||
      !std::isfinite(pose.y) || !std::isfinite(pose.yaw) ||
      !std::isfinite(additional_margin) || additional_margin<0) return false;
  const auto xy=grid.grid_coordinates(pose.x,pose.y);
  const double angle=wrap(pose.yaw-grid.origin_yaw);
  const double c=std::cos(angle),s=std::sin(angle);
  const double front=(rect.front+rect.padding+additional_margin)/grid.resolution;
  const double rear=(rect.rear+rect.padding+additional_margin)/grid.resolution;
  const double lat=(rect.half_width+rect.padding+additional_margin)/grid.resolution;
  const double half_long=0.5*(front+rear);
  const double longitudinal_offset=0.5*(front-rear);
  const double center_x=xy.first+c*longitudinal_offset;
  const double center_y=xy.second+s*longitudinal_offset;
  const double ext_x=std::abs(c)*half_long+std::abs(s)*lat;
  const double ext_y=std::abs(s)*half_long+std::abs(c)*lat;
  // Only cells touched by the oriented rectangle are checked. Unlike the old
  // circumscribed-disk check, unused cells outside the map do not block a pose.
  const int minx=static_cast<int>(std::floor(center_x-ext_x));
  const int maxx=static_cast<int>(std::floor(center_x+ext_x));
  const int miny=static_cast<int>(std::floor(center_y-ext_y));
  const int maxy=static_cast<int>(std::floor(center_y+ext_y));
  for (int iy=miny;iy<=maxy;++iy) {
    for (int ix=minx;ix<=maxx;++ix) {
      if (grid.blocked(ix,iy) && rectangle_intersects_cell(
            center_x,center_y,half_long,lat,c,s,ix,iy)) {
        if (blockage) {
          const bool outside=ix<0 || iy<0 || ix>=grid.width || iy>=grid.height;
          const int value=outside ? -2 : static_cast<int>(
            grid.values[static_cast<std::size_t>(iy)*grid.width+ix]);
          const double lx=(static_cast<double>(ix)+0.5)*grid.resolution;
          const double ly=(static_cast<double>(iy)+0.5)*grid.resolution;
          const double oc=std::cos(grid.origin_yaw), os=std::sin(grid.origin_yaw);
          *blockage={outside ? "OUT_OF_BOUNDS" : (value<0 ? "UNKNOWN" : "OCCUPIED"),
            ix,iy,value,grid.origin_x+oc*lx-os*ly,grid.origin_y+os*lx+oc*ly};
        }
        return false;
      }
    }
  }
  return true;
}
} // namespace husky_lattice
