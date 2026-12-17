#pragma once
#include "husky_state_lattice_planner/primitives.hpp"
#include <chrono>
#include <cstdint>
#include <limits>
#include <optional>
#include <queue>
#include <string>
#include <unordered_map>

namespace husky_lattice {
struct Result {
  bool success{false};
  std::string reason{"NOT_RUN"};
  std::vector<Pose> path;
  std::size_t expansions{0}, visited{0}, generated{0};
  double cost{0};
};
struct Key {
  int x,y,heading,gear;
  bool operator==(const Key & b) const {
    return x==b.x && y==b.y && heading==b.heading && gear==b.gear;
  }
};
struct KeyHash {
  std::size_t operator()(const Key & k) const {
    std::uint64_t v=static_cast<std::uint32_t>(k.x)*0x9e3779b185ebca87ULL ^
      static_cast<std::uint32_t>(k.y)*0xc2b2ae3d27d4eb4fULL ^
      static_cast<std::uint32_t>(k.heading)*0x165667b19e3779f9ULL ^
      static_cast<std::uint32_t>(k.gear+1)*0x85ebca77c2b2ae63ULL;
    return static_cast<std::size_t>(v^(v>>32));
  }
};

class Planner {
public:
  Planner(Grid grid,Rectangle footprint,Settings settings)
    : grid_(std::move(grid)), footprint_(footprint), cfg_(settings),
      motions_(make_primitives(settings)) {
    if (!grid_.valid() || !footprint_.valid()) throw std::invalid_argument("invalid grid or footprint");
  }
  bool pose_clear(const Pose & p,double extra_margin=0.0) const {
    return footprint_clear(grid_,footprint_,p,extra_margin);
  }
  const Grid & grid() const { return grid_; }
  Result plan(const Pose & start,const Pose & goal) const {
    using Clock=std::chrono::steady_clock;
    Result result;
    const auto deadline=Clock::now()+std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double>(cfg_.max_time_sec));
    auto expired=[&](){return Clock::now()>=deadline;};
    if (!std::isfinite(start.x)||!std::isfinite(start.y)||!std::isfinite(start.yaw)||
        !std::isfinite(goal.x)||!std::isfinite(goal.y)||!std::isfinite(goal.yaw)) {
      result.reason="BAD_POSE";return result;
    }
    if (!pose_clear(start)) {result.reason="START_COLLISION_OR_UNKNOWN";return result;}
    if (!pose_clear(goal)) {result.reason="GOAL_COLLISION_OR_UNKNOWN";return result;}
    const auto start_key=key_for(start,0);
    if (!start_key) {result.reason="START_OUTSIDE_GRID";return result;}
    struct Node {
      Pose pose;
      double g;
      std::size_t parent;
      Primitive edge; // immutable edge FROM parent pose TO this exact pose
      Key key;
    };
    struct Label {double cost;std::size_t node_id;};
    struct QueueItem {double f,g;std::size_t node_id;};
    struct Greater {
      bool operator()(const QueueItem & a,const QueueItem & b) const {
        return a.f==b.f?a.g<b.g:a.f>b.f;
      }
    };
    std::vector<Node> records;
    records.reserve(std::min(cfg_.max_search_records,static_cast<std::size_t>(100000)));
    std::unordered_map<Key,Label,KeyHash> best;
    std::priority_queue<QueueItem,std::vector<QueueItem>,Greater> queue;
    const auto h=[&](const Pose & p){return std::hypot(goal.x-p.x,goal.y-p.y);};
    records.push_back({start,0.0,0,{0.0,0.0},*start_key});
    best.emplace(*start_key,Label{0.0,0});
    queue.push({h(start),0.0,0});
    std::optional<std::size_t> terminal;
    std::optional<Primitive> terminal_edge;
    double terminal_g=std::numeric_limits<double>::infinity();
    while (!queue.empty()) {
      if (expired()) {result.reason="PLANNING_TIMEOUT";break;}
      if (result.expansions>=cfg_.max_expansions) {result.reason="EXPANSION_BUDGET";break;}
      const QueueItem top=queue.top(); queue.pop();
      const Node & node=records[top.node_id];
      const auto label=best.find(node.key);
      if (label==best.end() || label->second.node_id!=top.node_id) continue;
      // Stop once the cheapest queued admissible lower bound cannot beat a
      // fully validated, physically connected goal candidate.
      if (terminal && top.f>=terminal_g-1e-9) break;
      const Pose current=node.pose;
      const double current_g=node.g;
      const int old_gear=node.key.gear;
      const Key active_key=node.key;
      ++result.expansions;
      if (h(current)<=cfg_.goal_xy_tolerance &&
          std::abs(wrap(current.yaw-goal.yaw))<=cfg_.goal_yaw_tolerance &&
          top.node_id!=0) {
        if (current_g<terminal_g) {
          terminal=top.node_id;terminal_edge.reset();terminal_g=current_g;
        }
      }
      if (h(current)<=cfg_.goal_connection_max_length+1e-9) {
        for(const auto & edge:goal_connection_candidates(current,goal,cfg_)) {
          if (expired()) break;
          const Pose end=propagate(current,edge);
          const double err=std::hypot(end.x-goal.x,end.y-goal.y);
          if (err>cfg_.goal_xy_tolerance ||
              std::abs(wrap(end.yaw-goal.yaw))>cfg_.goal_yaw_tolerance ||
              !motion_clear(grid_,footprint_,cfg_,current,edge,expired)) continue;
          const double cost=current_g+edge_cost(edge,old_gear);
          if (cost<terminal_g) {
            terminal=top.node_id;terminal_edge=edge;terminal_g=cost;
          }
        }
      }
      for(const auto & edge:motions_) {
        if (expired()) break;
        const Pose next=propagate(current,edge);
        const auto key=key_for(next,edge.gear());
        if (!key || *key==active_key) continue;
        const double g=current_g+edge_cost(edge,old_gear);
        const auto old=best.find(*key);
        if (old!=best.end() && g>=old->second.cost-1e-9) continue;
        if (!motion_clear(grid_,footprint_,cfg_,current,edge,expired)) continue;
        if (records.size()>=cfg_.max_search_records) {
          result.reason="SEARCH_MEMORY_BUDGET";
          result.visited=best.size();result.generated=records.size();
          return result;
        }
        const std::size_t id=records.size();
        // Never change a published node or parent. A better route gets a NEW
        // immutable record; older descendants retain valid geometric edges.
        records.push_back({next,g,top.node_id,edge,*key});
        best[*key]=Label{g,id};
        queue.push({g+h(next),g,id});
      }
    }
    result.visited=best.size();result.generated=records.size();
    if (!terminal) {
      if (result.reason=="NOT_RUN") result.reason="NO_PATH";
      return result;
    }
    // Construct parent chain using immutable records only. The chain is
    // acyclic because parents were created before their descendants.
    std::vector<std::size_t> backwards;
    for(std::size_t id=*terminal;;id=records[id].parent) {
      backwards.push_back(id);
      if (id==0) break;
      if (backwards.size()>records.size()) {result.reason="PARENT_CHAIN_INVALID";return result;}
    }
    std::reverse(backwards.begin(),backwards.end());
    result.path.push_back(records.front().pose);
    auto emit=[&](const Pose & a,const Primitive & edge)->bool {
      const int steps=samples_for(footprint_,cfg_,edge);
      if(result.path.size()+static_cast<std::size_t>(steps)>cfg_.path_sample_hard_limit)
        return false;
      if(!motion_clear(grid_,footprint_,cfg_,a,edge,expired)) return false;
      for(int j=1;j<=steps;++j)
        result.path.push_back(propagate(a,edge,static_cast<double>(j)/steps));
      return true;
    };
    for(std::size_t i=1;i<backwards.size();++i) {
      const auto & rec=records[backwards[i]];
      const Pose a=records[backwards[i-1]].pose;
      const Pose end=propagate(a,rec.edge);
      if(std::hypot(end.x-rec.pose.x,end.y-rec.pose.y)>1e-8 ||
         std::abs(wrap(end.yaw-rec.pose.yaw))>1e-8 || !emit(a,rec.edge)) {
        result.path.clear();result.reason=expired()?"PLANNING_TIMEOUT":"RECONSTRUCTION_INVALID";
        return result;
      }
    }
    if (terminal_edge && !emit(records[*terminal].pose,*terminal_edge)) {
      result.path.clear();result.reason=expired()?"PLANNING_TIMEOUT":"GOAL_CONNECTION_INVALID";
      return result;
    }
    if (expired()) {result.path.clear();result.reason="PLANNING_TIMEOUT";return result;}
    if(result.path.size()<2) {result.path.clear();result.reason="NO_TRANSLATIONAL_PATH";return result;}
    const Pose end=result.path.back();
    if(std::hypot(end.x-goal.x,end.y-goal.y)>cfg_.goal_xy_tolerance ||
       std::abs(wrap(end.yaw-goal.yaw))>cfg_.goal_yaw_tolerance) {
      result.path.clear();result.reason="GOAL_TOLERANCE_MISS";return result;
    }
    result.success=true;result.reason="OK";result.cost=terminal_g;
    return result;
  }
private:
  std::optional<Key> key_for(const Pose & pose,int gear) const {
    const auto cell=grid_.cell(pose.x,pose.y);
    if(!cell) return {};
    const int bin=static_cast<int>(std::lround(wrap(pose.yaw)*cfg_.yaw_bins/TAU));
    const int wrapped_bin=(bin%cfg_.yaw_bins+cfg_.yaw_bins)%cfg_.yaw_bins;
    return Key{cell->first,cell->second,wrapped_bin,gear};
  }
  double edge_cost(const Primitive & m,int previous_gear) const {
    double c=std::abs(m.signed_length);
    if(m.curved()) c*=cfg_.curve_penalty;
    if(m.gear()<0) c*=cfg_.reverse_penalty;
    if(previous_gear && previous_gear!=m.gear()) c+=cfg_.direction_change_cost;
    return c;
  }
  Grid grid_;
  Rectangle footprint_;
  Settings cfg_;
  std::vector<Primitive> motions_;
};
} // namespace husky_lattice
