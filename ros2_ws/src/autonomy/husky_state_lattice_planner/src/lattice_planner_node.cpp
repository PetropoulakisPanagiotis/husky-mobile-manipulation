#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <iostream>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mrpt_nav_interfaces/srv/make_plan_to.hpp"
#include "mrpt_msgs/msg/waypoint.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "husky_state_lattice_planner/lattice_search.hpp"

namespace {
using husky_lattice::Pose;
using husky_lattice::PI;
using husky_lattice::wrap;
using Clock = std::chrono::steady_clock;

std::optional<double> planar_yaw(const geometry_msgs::msg::Quaternion & q) {
  if (!std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.z)||!std::isfinite(q.w)) return {};
  const double norm2=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
  if (norm2<1e-12 || !std::isfinite(norm2)) return {};
  const double x=q.x/std::sqrt(norm2),y=q.y/std::sqrt(norm2),z=q.z/std::sqrt(norm2),w=q.w/std::sqrt(norm2);
  const double roll=std::atan2(2*(w*x+y*z),1-2*(x*x+y*y));
  const double sinp=2*(w*y-z*x);
  const double pitch=std::abs(sinp)>=1?std::copysign(PI/2,sinp):std::asin(sinp);
  if (std::abs(roll)>5*PI/180 ||std::abs(pitch)>5*PI/180) return {};
  return wrap(std::atan2(2*(w*z+x*y),1-2*(y*y+z*z)));
}
geometry_msgs::msg::Quaternion quaternion(double yaw) {
  geometry_msgs::msg::Quaternion q;
  q.w=std::cos(yaw/2);q.z=std::sin(yaw/2);return q;
}
bool pose_finite(const geometry_msgs::msg::Pose & p) {
  return std::isfinite(p.position.x)&&std::isfinite(p.position.y)&&std::isfinite(p.position.z);
}
} // namespace

class LatticePlannerNode final : public rclcpp::Node {
public:
  LatticePlannerNode() : Node("husky_state_lattice_planner_node") {
    global_frame_=declare_parameter<std::string>("global_frame","map");
    robot_frame_=declare_parameter<std::string>("robot_frame","base_footprint");
    grid_topic_=declare_parameter<std::string>("grid_topic","navigation/octomap/projected_map");
    service_name_=declare_parameter<std::string>("planner_service","husky_state_lattice_planner_node/make_plan_to");
    grid_is_static_=declare_parameter<bool>("grid_is_static",false);
    grid_max_age_=declare_parameter<double>("grid_max_age_sec",3.0);
    tf_max_age_=declare_parameter<double>("robot_tf_max_age_sec",0.5);
    request_timeout_=declare_parameter<double>("max_request_time_sec",6.0);
    max_pose_change_=declare_parameter<double>("final_start_pose_max_translation_change",0.25);
    max_yaw_change_=declare_parameter<double>("final_start_pose_max_yaw_change",0.35);
    exact_goal_append_max_=declare_parameter<double>("max_exact_goal_append_distance",0.075);
    require_header_stamp_=declare_parameter<bool>("require_grid_header_stamp",true);

    footprint_.front=declare_parameter<double>("footprint_front",0.550);
    footprint_.rear=declare_parameter<double>("footprint_rear",0.660);
    footprint_.half_width=declare_parameter<double>("footprint_half_width",0.405);
    footprint_.padding=declare_parameter<double>("footprint_padding",0.025);

    cfg_.yaw_bins=declare_parameter<int>("yaw_bins",32);
    cfg_.straight_step=declare_parameter<double>("straight_step_m",0.15);
    cfg_.short_step=declare_parameter<double>("short_step_m",0.075);
    cfg_.long_step=declare_parameter<double>("long_step_m",0.30);
    cfg_.minimum_turn_radius=declare_parameter<double>("minimum_turn_radius_m",0.45);
    cfg_.intermediate_turn_radius=declare_parameter<double>("intermediate_turn_radius_m",0.65);
    cfg_.wide_turn_radius=declare_parameter<double>("wide_turn_radius_m",0.95);
    cfg_.collision_step=declare_parameter<double>("collision_check_step_m",0.025);
    cfg_.goal_xy_tolerance=declare_parameter<double>("goal_xy_tolerance_m",0.055);
    cfg_.goal_yaw_tolerance=declare_parameter<double>("goal_yaw_tolerance_rad",0.05);
    cfg_.goal_connection_max_length=declare_parameter<double>("goal_connection_max_length_m",0.50);
    cfg_.goal_connection_max_yaw=declare_parameter<double>("goal_connection_max_yaw_rad",0.80);
    cfg_.goal_connection_xy_fit=declare_parameter<double>("goal_connection_xy_fit_m",0.02);
    cfg_.reverse_penalty=declare_parameter<double>("reverse_penalty",1.25);
    cfg_.curve_penalty=declare_parameter<double>("curve_penalty",1.08);
    cfg_.direction_change_cost=declare_parameter<double>("direction_change_cost",0.15);
    cfg_.max_time_sec=declare_parameter<double>("max_planning_time_sec",5.0);
    const int max_expansions=declare_parameter<int>("max_expansions",120000);
    if (max_expansions <= 0) throw std::invalid_argument("max_expansions must be positive");
    cfg_.max_expansions=static_cast<std::size_t>(max_expansions);
    cfg_.allow_reverse=declare_parameter<bool>("allow_reverse",true);
    const int max_records=declare_parameter<int>("max_search_records",450000);
    if (max_records<=0) throw std::invalid_argument("max_search_records must be positive");
    cfg_.max_search_records=static_cast<std::size_t>(max_records);
    const int max_samples=declare_parameter<int>("path_sample_hard_limit",200000);
    if(max_samples<2) throw std::invalid_argument("path_sample_hard_limit must be >= 2");
    cfg_.path_sample_hard_limit=static_cast<std::size_t>(max_samples);
    occupied_threshold_=declare_parameter<int>("occupancy_threshold",50);
    unknown_is_obstacle_=declare_parameter<bool>("unknown_is_obstacle",true);
    if (global_frame_.empty()||robot_frame_.empty()||grid_topic_.empty()||service_name_.empty()||
        !std::isfinite(grid_max_age_)||grid_max_age_<=0||
        !std::isfinite(tf_max_age_)||tf_max_age_<=0||
        !std::isfinite(request_timeout_)||request_timeout_<=cfg_.max_time_sec||
        !std::isfinite(max_pose_change_)||max_pose_change_<=0||
        !std::isfinite(max_yaw_change_)||max_yaw_change_<=0||
        !std::isfinite(exact_goal_append_max_)||exact_goal_append_max_<=0||
        cfg_.goal_xy_tolerance>exact_goal_append_max_||
        occupied_threshold_<1||occupied_threshold_>100)
      throw std::invalid_argument("invalid node params / manager goal append contract");
    const bool append_exact_goal=declare_parameter<bool>("append_exact_goal",true);
    if (!append_exact_goal) throw std::invalid_argument("GlobalPlanManager requires append_exact_goal=true");
    const std::string grid_source=declare_parameter<std::string>("grid_source","octomap");
    if (grid_source!="octomap") throw std::invalid_argument("only external OccupancyGrid source is currently supported");
    cfg_.validate();
    // Validate footprint early without requiring a real map.
    if (!(footprint_.front>0 && footprint_.rear>0 && footprint_.half_width>0 &&
          footprint_.padding>=0 && std::isfinite(footprint_.front)&&std::isfinite(footprint_.rear)&&
          std::isfinite(footprint_.half_width)&&std::isfinite(footprint_.padding)))
      throw std::invalid_argument("invalid footprint dimensions");

    tf_buffer_=std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_=std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    grid_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    service_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions options;
    options.callback_group=grid_group_;
    auto qos=rclcpp::QoS(rclcpp::KeepLast(1)).reliable();
    if (grid_is_static_) qos.transient_local();
    sub_=create_subscription<nav_msgs::msg::OccupancyGrid>(grid_topic_,qos,
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg){on_grid(std::move(msg));},options);
    service_=create_service<mrpt_nav_interfaces::srv::MakePlanTo>(service_name_,
      [this](const std::shared_ptr<mrpt_nav_interfaces::srv::MakePlanTo::Request> req,
             std::shared_ptr<mrpt_nav_interfaces::srv::MakePlanTo::Response> resp){handle(req,resp);},
      rmw_qos_profile_services_default,service_group_);
    RCLCPP_INFO(get_logger(),"Custom forward/reverse arc lattice (no Nav2): grid='%s' service='%s'",
      grid_topic_.c_str(),service_name_.c_str());
  }
private:
  void on_grid(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
    if (msg->header.frame_id!=global_frame_) {
      RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),3000,"Rejected map frame '%s', expected '%s'",
        msg->header.frame_id.c_str(),global_frame_.c_str());return;
    }
    husky_lattice::Grid test;
    test.width=static_cast<int>(msg->info.width);test.height=static_cast<int>(msg->info.height);
    test.resolution=msg->info.resolution;
    test.origin_x=msg->info.origin.position.x;test.origin_y=msg->info.origin.position.y;
    const auto origin_yaw=planar_yaw(msg->info.origin.orientation);
    if (!origin_yaw) {RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),3000,"Map origin quaternion invalid/non-planar");return;}
    test.origin_yaw=*origin_yaw;
    test.occupied_threshold=occupied_threshold_;test.unknown_is_obstacle=unknown_is_obstacle_;
    test.values=msg->data;
    if (!test.valid() || std::any_of(test.values.begin(),test.values.end(),
        [](std::int8_t v){return v < -1 || v > 100;})) {
      RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),3000,"Rejected malformed grid/cell range");return;
    }
    const rclcpp::Time header_time(msg->header.stamp,get_clock()->get_clock_type());
    if (!grid_is_static_ && require_header_stamp_ && header_time.nanoseconds()==0) {
      RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),3000,"Grid has zero timestamp");return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    grid_=std::move(msg);
    last_receive_time_=now();
    ++grid_revision_;
  }
  bool fresh_grid(const nav_msgs::msg::OccupancyGrid & grid, const rclcpp::Time & received) const {
    if (grid_is_static_) return true;
    const double recv_age=(now()-received).seconds();
    if (!std::isfinite(recv_age)||recv_age< -0.05||recv_age>grid_max_age_) return false;
    if (require_header_stamp_) {
      const rclcpp::Time stamp(grid.header.stamp,get_clock()->get_clock_type());
      const double age=(now()-stamp).seconds();
      if (!std::isfinite(age)||age < -0.05||age>grid_max_age_) return false;
    }
    return true;
  }
  std::optional<Pose> current_robot_pose() const {
    geometry_msgs::msg::TransformStamped transform;
    try { transform=tf_buffer_->lookupTransform(global_frame_,robot_frame_,tf2::TimePointZero); }
    catch (const tf2::TransformException & e) {
      RCLCPP_WARN(get_logger(),"Cannot get robot TF: %s",e.what());return {};
    }
    const rclcpp::Time stamp(transform.header.stamp,get_clock()->get_clock_type());
    if (stamp.nanoseconds()==0) {RCLCPP_WARN(get_logger(),"Rejecting zero timestamp robot TF");return {};}
    const double age=(now()-stamp).seconds();
    if (!std::isfinite(age)||age< -0.05||age>tf_max_age_) {
      RCLCPP_WARN(get_logger(),"Rejecting stale/future robot TF age=%.3f",age);return {};
    }
    const auto yaw=planar_yaw(transform.transform.rotation);
    if (!yaw || !std::isfinite(transform.transform.translation.x)||
        !std::isfinite(transform.transform.translation.y)||
        !std::isfinite(transform.transform.translation.z)) return {};
    return Pose{transform.transform.translation.x,transform.transform.translation.y,*yaw};
  }
  void handle(const std::shared_ptr<mrpt_nav_interfaces::srv::MakePlanTo::Request> req,
              std::shared_ptr<mrpt_nav_interfaces::srv::MakePlanTo::Response> resp) {
    const auto request_started=Clock::now();
    auto request_timed_out=[&](){return std::chrono::duration<double>(Clock::now()-request_started).count()>request_timeout_;};
    resp->valid_path_found=false;
    resp->waypoints.header.frame_id=global_frame_;
    resp->waypoints.header.stamp=now();
    resp->waypoints.waypoints.clear();
    auto fail=[this](const std::string & reason){RCLCPP_WARN(get_logger(),"Lattice planning refused: %s",reason.c_str());};
    if (req->target.header.frame_id!=global_frame_ || !pose_finite(req->target.pose)) {
      fail("invalid goal position/frame");return;
    }
    const auto goal_yaw=planar_yaw(req->target.pose.orientation);
    if (!goal_yaw) {fail("invalid/nonplanar goal yaw");return;}
    const Pose goal{req->target.pose.position.x,req->target.pose.position.y,*goal_yaw};
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr map;
    rclcpp::Time recv_time(0,0,get_clock()->get_clock_type());
    std::uint64_t revision=0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      map=grid_; recv_time=last_receive_time_;revision=grid_revision_;
    }
    if (!map) {fail("no OccupancyGrid received");return;}
    if (!fresh_grid(*map,recv_time)) {fail("stale OccupancyGrid");return;}
    const auto initial=current_robot_pose();
    if (!initial) {fail("robot TF not valid/fresh");return;}
    husky_lattice::Grid converted;
    converted.width=static_cast<int>(map->info.width);
    converted.height=static_cast<int>(map->info.height);
    converted.resolution=map->info.resolution;
    converted.origin_x=map->info.origin.position.x;
    converted.origin_y=map->info.origin.position.y;
    const auto map_yaw=planar_yaw(map->info.origin.orientation);
    if (!map_yaw) {fail("invalid map origin orientation");return;}
    converted.origin_yaw=*map_yaw;
    converted.values=map->data;
    converted.occupied_threshold=occupied_threshold_;
    converted.unknown_is_obstacle=unknown_is_obstacle_;
    husky_lattice::Result result;
    try {
      husky_lattice::Planner planner(std::move(converted),footprint_,cfg_);
      result=planner.plan(*initial,goal);
      if (!result.success) {
        if (result.reason=="GOAL_COLLISION_OR_UNKNOWN" ||
            result.reason=="START_COLLISION_OR_UNKNOWN") {
          const bool goal_blocked=result.reason=="GOAL_COLLISION_OR_UNKNOWN";
          const Pose & checked=goal_blocked ? goal : *initial;
          husky_lattice::FootprintBlockage hit;
          if (!husky_lattice::footprint_clear(
                planner.grid(),footprint_,checked,0.0,&hit) && hit.reason) {
            RCLCPP_WARN(get_logger(),
              "%s footprint blocked: %s cell=(%d,%d) value=%d "
              "cell_world=(%.3f,%.3f) pose=(%.3f,%.3f,%.3f rad)",
              goal_blocked ? "Goal" : "Start",hit.reason,hit.ix,hit.iy,
              hit.occupancy,hit.world_x,hit.world_y,
              checked.x,checked.y,checked.yaw);
          }
        }
        fail(result.reason);return;
      }
      if (result.path.size()<2) {fail("goal-only path unsupported by GlobalPlanManager");return;}
      const auto & last=result.path.back();
      const double delta=std::hypot(goal.x-last.x,goal.y-last.y);
      if (delta>exact_goal_append_max_) {fail("lattice endpoint exceeds exact-goal append contract");return;}
      // The planner has already checked a continuous translational connection.
      // Reject terminal yaw jumps rather than creating an implicit rotation.
      if (std::abs(wrap(goal.yaw-last.yaw))>cfg_.goal_yaw_tolerance ||
          !planner.pose_clear(goal)) {
        fail("terminal pose not admissible");return;
      }
    } catch (const std::exception & e) {fail(e.what());return;}
    if (request_timed_out()) {fail("whole service request deadline exceeded");return;}
    const auto final_pose=current_robot_pose();
    if (!final_pose || std::hypot(final_pose->x-initial->x,final_pose->y-initial->y)>max_pose_change_ ||
        std::abs(wrap(final_pose->yaw-initial->yaw))>max_yaw_change_) {
      fail("start pose changed during planning");return;
    }
    // New map data is normal during live navigation. Re-admit the entire
    // sampled path on the latest authoritative snapshot instead of failing
    // simply because a revision arrived. A second update during admission
    // triggers a bounded retry; fail closed if updates never stabilize.
    bool latest_checked=false;
    for (int attempt=0; attempt<3 && !request_timed_out(); ++attempt) {
      nav_msgs::msg::OccupancyGrid::ConstSharedPtr latest;
      rclcpp::Time received(0,0,get_clock()->get_clock_type());
      std::uint64_t current_revision=0;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        latest=grid_;received=last_receive_time_;current_revision=grid_revision_;
      }
      if (!latest || !fresh_grid(*latest,received)) {fail("latest grid missing or stale");return;}
      if (latest!=map) {
        husky_lattice::Grid current;
        current.width=static_cast<int>(latest->info.width);
        current.height=static_cast<int>(latest->info.height);
        current.resolution=latest->info.resolution;
        current.origin_x=latest->info.origin.position.x;
        current.origin_y=latest->info.origin.position.y;
        const auto yaw=planar_yaw(latest->info.origin.orientation);
        if (!yaw) {fail("latest grid invalid origin");return;}
        current.origin_yaw=*yaw;current.values=latest->data;
        current.occupied_threshold=occupied_threshold_;
        current.unknown_is_obstacle=unknown_is_obstacle_;
        if (!current.valid()) {fail("latest grid malformed");return;}
        // Samples in the returned path are no further apart (for any
        // footprint point) than collision_check_step_m. Half that bound
        // covers the swept area between the neighboring checked samples.
        const double margin=cfg_.collision_step*0.5+1e-8;
        for(const auto & p:result.path) {
          if(request_timed_out() || !husky_lattice::footprint_clear(current,footprint_,p,margin)) {
            fail("latest occupancy grid obstructs path or timed out");return;
          }
        }
        if(!husky_lattice::footprint_clear(current,footprint_,goal,margin)) {
          fail("latest occupancy grid obstructs goal");return;
        }
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if(grid_revision_==current_revision && grid_==latest) {
          revision=current_revision;
          latest_checked=true;
        }
      }
      if(latest_checked) break;
    }
    if(!latest_checked) {fail("latest grid changed throughout admission");return;}
    if (request_timed_out()) {fail("request timed out before publication");return;}
    resp->waypoints.waypoints.reserve(result.path.size()+1);
    for (auto & p : result.path) {
      mrpt_msgs::msg::Waypoint waypoint;
      waypoint.target.position.x=p.x;waypoint.target.position.y=p.y;
      waypoint.target.position.z=req->target.pose.position.z;
      waypoint.target.orientation=quaternion(p.yaw);
      resp->waypoints.waypoints.push_back(std::move(waypoint));
    }
    mrpt_msgs::msg::Waypoint exact_goal;
    exact_goal.target=req->target.pose;
    resp->waypoints.waypoints.push_back(std::move(exact_goal));
    resp->waypoints.header.stamp=now();
    resp->valid_path_found=true;
    RCLCPP_INFO(get_logger(),"Lattice accepted: map_rev=%llu samples=%zu expansions=%zu records=%zu cost=%.2f",
      static_cast<unsigned long long>(revision),result.path.size(),result.expansions,result.generated,result.cost);
  }
  std::string global_frame_,robot_frame_,grid_topic_,service_name_;
  bool grid_is_static_{false},require_header_stamp_{true},unknown_is_obstacle_{true};
  double grid_max_age_{3},tf_max_age_{.5},request_timeout_{6.0},max_pose_change_{.25},max_yaw_change_{.35},exact_goal_append_max_{.075};
  int occupied_threshold_{50};
  husky_lattice::Rectangle footprint_;
  husky_lattice::Settings cfg_;
  mutable std::mutex mutex_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_;
  rclcpp::Time last_receive_time_{0,0,RCL_ROS_TIME};
  std::uint64_t grid_revision_{0};
  rclcpp::CallbackGroup::SharedPtr grid_group_,service_group_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
  rclcpp::Service<mrpt_nav_interfaces::srv::MakePlanTo>::SharedPtr service_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};
int main(int argc,char ** argv) {
  rclcpp::init(argc,argv);
  try {
    auto node=std::make_shared<LatticePlannerNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),3);
    executor.add_node(node);
    executor.spin();
  } catch(const std::exception & e) {
    std::cerr<<"husky_state_lattice_planner fatal: "<<e.what()<<std::endl;
    rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();return 0;
}
