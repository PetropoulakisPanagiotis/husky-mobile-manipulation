#include "husky_state_lattice_planner/lattice_search.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
using namespace husky_lattice;
#define CHECK(x) do { if (!(x)) throw std::runtime_error(std::string(__FILE__)+":"+std::to_string(__LINE__)+" failed: " #x); } while (0)
static Grid open_grid(int width=160,int height=160,double res=.075) {
  Grid g;g.width=width;g.height=height;g.resolution=res;g.values.assign(width*height,0);return g;
}
static Rectangle small() {return {.20,.20,.15,.0};}
static Settings params() {Settings s;s.max_time_sec=2.5;s.max_expansions=45000;return s;}
static void pass(const char * name) {std::cout<<"PASS "<<name<<"\n";}
static void test_grid() {
  auto g=open_grid();CHECK(g.valid());CHECK(g.cell(1.0,1.0));CHECK(!g.cell(-.001,0));
  CHECK(g.blocked(-1,0));g.origin_x=-1;g.origin_y=-2;g.origin_yaw=.3;
  const auto xy=g.grid_coordinates(-1,-2);CHECK(std::abs(xy.first)<1e-12);
  pass("grid geometry, rotated origin, bounds");
}
static void test_footprint() {
  Grid g=open_grid(60,60,.1);Rectangle r{.24,.24,.12,0.0};
  // At x=.26, rectangle fits in x>=0. Old bounding-disk test rejects this.
  CHECK(footprint_clear(g,r,{.26,2.0,0}));
  CHECK(!footprint_clear(g,r,{.20,2.0,0}));
  pass("accurate map-edge footprint without circumscribed-disk false block");
  // Occupied grid cell near rectangle corner where the box does not overlap.
  auto isolated=open_grid(80,80,.1);isolated.values[21*80+23]=100;
  CHECK(footprint_clear(isolated,Rectangle{.20,.20,.10,0.0},{2.0,2.0,0}));
  isolated.values[20*80+20]=100;
  CHECK(!footprint_clear(isolated,Rectangle{.20,.20,.10,0.0},{2.0,2.0,0}));
  pass("SAT tests occupied squares, not enlarged circle");
  auto unknown=open_grid();unknown.values[50*160+50]=-1;
  CHECK(!footprint_clear(unknown,small(),{3.8,3.8,0}));
  unknown.unknown_is_obstacle=false;
  CHECK(footprint_clear(unknown,small(),{3.8,3.8,0}));
  pass("unknown policy");
  auto rot=open_grid();rot.values[50*160+50]=100;
  CHECK(!footprint_clear(rot,small(),{3.75,3.75,PI/4}));
  pass("rotated rectangular collision");
}
static void test_primitives() {
  auto c=params();auto motions=make_primitives(c);
  CHECK(!motions.empty());
  for(const auto & m:motions) {CHECK(std::abs(m.signed_length)>1e-8);CHECK(std::isfinite(m.heading_change));}
  const auto a=Pose{4,4,0};
  CHECK(propagate(a,{-0.2,0}).x<4);
  auto arc=Primitive{.65*(TAU/c.yaw_bins),TAU/c.yaw_bins};
  const auto b=propagate(a,arc);
  CHECK(b.x>4 && b.y>4 && b.yaw>0);
  CHECK(std::hypot(b.x-a.x,b.y-a.y)>0);
  pass("forward/reverse motions, true arcs, never stationary");
  const auto goal=propagate(a,arc);
  auto candidates=goal_connection_candidates(a,goal,c);
  CHECK(!candidates.empty());
  bool found=false;for(const auto & edge:candidates) {
    const Pose p=propagate(a,edge);
    if(std::hypot(p.x-goal.x,p.y-goal.y)<1e-6) found=true;
  }
  CHECK(found);
  CHECK(goal_connection_candidates(a,a,c).empty());
  pass("continuous arc goal attachment without turning in place");
  // Regression: a direct straight chord to a lateral target is not executable.
  CHECK(goal_connection_candidates({4,4,0},{4,4.4,0},c).empty());
  pass("lateral shortcut rejected");
}
static void test_search() {
  auto g=open_grid(); auto c=params();Planner planner(g,small(),c);
  const auto result=planner.plan({2,2,0},{3.2,2,0});
  CHECK(result.success);CHECK(result.path.size()>3);CHECK(result.reason=="OK");
  CHECK(result.path.size()<c.path_sample_hard_limit);
  CHECK(std::hypot(result.path.back().x-3.2,result.path.back().y-2)<c.goal_xy_tolerance);
  for(std::size_t i=1;i<result.path.size();++i) {
    const auto & a=result.path[i-1];const auto & b=result.path[i];
    CHECK(std::hypot(b.x-a.x,b.y-a.y)>1e-8);
    CHECK(planner.pose_clear(b));
  }
  pass("immutable A* records reconstruct a continuous forward path");
  auto reverse=planner.plan({3.2,2,0},{2.0,2,0});
  CHECK(reverse.success);CHECK(reverse.path.back().x<reverse.path.front().x);
  pass("reverse corridor travel");
  auto unavailable=planner.plan({2,2,0},{2,2,PI/2});
  // A change of heading at the original position is possible via a driving
  // loop in a sufficiently large room. Every path segment must translate.
  if (unavailable.success) {
    for (std::size_t i=1;i<unavailable.path.size();++i)
      CHECK(std::hypot(unavailable.path[i].x-unavailable.path[i-1].x,
                       unavailable.path[i].y-unavailable.path[i-1].y)>1e-8);
  }
  pass("heading changes require actual translation");
  auto barrier=open_grid();for(int y=0;y<barrier.height;++y) barrier.values[y*barrier.width+80]=100;
  auto blocked=Planner(barrier,small(),c).plan({2,4,0},{9,4,0});
  CHECK(!blocked.success && blocked.path.empty());
  pass("disconnected regions fail safely");
}
static void test_corridor() {
  // Physical Husky model from the prior A* config; mapped corridor width
  // = (58-39-1)*0.075=1.35 m between the occupied wall rows.
  auto g=open_grid(170,125);
  for(int x=0;x<g.width;++x) {g.values[39*g.width+x]=100;g.values[58*g.width+x]=100;}
  auto c=params();c.max_time_sec=4.0;c.max_expansions=100000;
  Planner planner(g,{.550,.660,.405,.025},c);
  auto r=planner.plan({2.25,3.675,0},{8.1,3.675,0});
  if(!r.success) std::cerr<<"corridor failure "<<r.reason<<" visited "<<r.visited<<"\n";
  CHECK(r.success);CHECK(r.path.size()>25);
  for(const auto & p:r.path) CHECK(planner.pose_clear(p));
  pass("full-sized rectangular Husky crosses straight corridor");
}
static void test_swept_collision() {
  auto g=open_grid(90,90,.05);auto c=params();
  const auto m=Primitive{.50,PI/2};
  const Pose start{2,2,0};
  Rectangle rect{.24,.24,.14,.01};
  CHECK(motion_clear(g,rect,c,start,m));
  const auto middle=propagate(start,m,0.5);
  const auto ij=g.cell(middle.x,middle.y);
  CHECK(ij);g.values[ij->second*g.width+ij->first]=100;
  CHECK(!motion_clear(g,rect,c,start,m));
  pass("sampled swept arc rejects an intermediate obstacle");
}
static void test_ninety_degree_corridor() {
  // L-shaped free corridor, approximately 1.8-2.0 m between occupied walls.
  // The entire map outside the corridors is blocked; the route must change
  // heading while MOVING, with the full Husky rectangle collision-checked.
  auto g=open_grid(170,160);
  std::fill(g.values.begin(),g.values.end(),100);
  for(int y=28;y<=53;++y) for(int x=12;x<=99;++x) g.values[y*g.width+x]=0;
  for(int y=28;y<=145;++y) for(int x=72;x<=100;++x) g.values[y*g.width+x]=0;
  auto c=params();c.max_time_sec=8.0;c.max_expansions=120000;
  Planner p(g,{.550,.660,.405,.025},c);
  auto r=p.plan({2.0,3.05,0},{6.45,8.0,PI/2});
  if(!r.success) std::cerr<<"corner failure: "<<r.reason<<" expansions="<<r.expansions<<"\n";
  CHECK(r.success);CHECK(r.path.size()>50);
  bool heading_changed=false;
  for(std::size_t i=1;i<r.path.size();++i) {
    const auto & a=r.path[i-1], & b=r.path[i];
    CHECK(std::hypot(b.x-a.x,b.y-a.y)>1e-8);
    if(std::abs(wrap(b.yaw-a.yaw))>1e-5) heading_changed=true;
    CHECK(p.pose_clear(b));
  }
  CHECK(heading_changed);
  pass("full Husky traverses an L-shaped corridor with moving arcs");
}
static void test_bad_params() {
  auto c=params();c.yaw_bins=7;bool threw=false;
  try {Planner planner(open_grid(),small(),c);}catch(const std::invalid_argument &){threw=true;}
  CHECK(threw);
  pass("invalid parameters rejected");
}
int main() {
  try {
    test_grid();test_footprint();test_primitives();test_search();
    test_corridor();test_ninety_degree_corridor();test_swept_collision();test_bad_params();
    std::cout<<"ALL STANDALONE TESTS PASSED\n";
    return 0;
  }catch(const std::exception & e){std::cerr<<"FAILED: "<<e.what()<<"\n";return 1;}
}
