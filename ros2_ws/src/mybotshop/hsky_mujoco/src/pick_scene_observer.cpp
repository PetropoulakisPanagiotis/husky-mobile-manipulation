#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <mujoco/mujoco.h>
#include <mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "hsky_sim_interfaces/srv/observe_pick_scene.hpp"

namespace hsky_mujoco
{
namespace
{
using Observe = hsky_sim_interfaces::srv::ObservePickScene;
using Grasp = std_srvs::srv::SetBool;
using GraspService = rclcpp::Service<Grasp>;
using Clock = std::chrono::steady_clock;

constexpr mjtNum kGripperOpeningThreshold = 0.05;

struct Snapshot
{
  geometry_msgs::msg::Pose cube_pose;
  geometry_msgs::msg::Pose table_pose;
  unsigned int generation;
  bool held;
  bool pad_contact;
};

struct GraspReply
{
  bool success;
  const char * message;
};

struct GraspRequest
{
  std::shared_ptr<rmw_request_id_t> header;
  Clock::time_point deadline;
  unsigned int generation;
  bool engage;
  std::optional<mjtNum> simulation_deadline;
  std::optional<GraspReply> reply;
};

struct SceneState
{
  geometry_msgs::msg::Vector3 cube_size;
  geometry_msgs::msg::Vector3 table_size;
  std::atomic_uint generation{0};
  std::mutex mutex;
  std::optional<Snapshot> snapshot;
  std::optional<GraspRequest> grasp;
  bool closed = false;
};

bool grasp_expired(GraspRequest & request, unsigned int generation, Clock::time_point now)
{
  if (request.generation != generation) {
    request.reply = GraspReply{false, "The simulation was reset before the grasp request completed"};
  } else if (now >= request.deadline) {
    request.reply = GraspReply{false, request.simulation_deadline ?
      "Both finger pads must exert force on the cube before grasp assistance can engage" :
      "MuJoCo did not advance while waiting for the grasp request"};
  }
  return request.reply.has_value();
}

void send_grasp_reply(GraspService & service, rmw_request_id_t & header, GraspReply reply)
{
  Grasp::Response response;
  response.success = reply.success;
  response.message = reply.message;
  service.send_response(header, response);
}

geometry_msgs::msg::Vector3 box_size(const mjModel & model, int geom_id)
{
  const mjtNum * size = model.geom_size + 3 * geom_id;
  geometry_msgs::msg::Vector3 result;
  result.x = 2 * size[0];
  result.y = 2 * size[1];
  result.z = 2 * size[2];
  return result;
}

geometry_msgs::msg::Pose relative_pose(const mjData & data, int geom_id, int site_id)
{
  const mjtNum * reference_rotation = data.site_xmat + 9 * site_id;
  mjtNum offset[3];
  mju_sub3(offset, data.geom_xpos + 3 * geom_id, data.site_xpos + 3 * site_id);
  mjtNum position[3];
  mju_mulMatTVec(position, reference_rotation, offset, 3, 3);

  mjtNum rotation[9];
  mju_mulMatTMat(rotation, reference_rotation, data.geom_xmat + 9 * geom_id, 3, 3, 3);
  mjtNum quaternion[4];
  mju_mat2Quat(quaternion, rotation);

  geometry_msgs::msg::Pose result;
  result.position.x = position[0];
  result.position.y = position[1];
  result.position.z = position[2];
  result.orientation.w = quaternion[0];
  result.orientation.x = quaternion[1];
  result.orientation.y = quaternion[2];
  result.orientation.z = quaternion[3];
  return result;
}
}  // namespace

class PickSceneObserver : public mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase
{
public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel * model, mjData *) override
  {
    model_ = model;
    cube_ = mj_name2id(model, mjOBJ_GEOM, "pick_cube");
    table_ = mj_name2id(model, mjOBJ_GEOM, "pick_table");
    reference_ = mj_name2id(model, mjOBJ_SITE, "pick_reference");
    left_pad_ = mj_name2id(model, mjOBJ_GEOM, "gripper_left_inner_finger_pad_collision");
    right_pad_ = mj_name2id(model, mjOBJ_GEOM, "gripper_right_inner_finger_pad_collision");
    weld_ = mj_name2id(model, mjOBJ_EQUALITY, "pick_cube_grasp");
    gripper_body_ = mj_name2id(model, mjOBJ_BODY, "arm_link6");
    cube_body_ = mj_name2id(model, mjOBJ_BODY, "pick_cube_link");
    gripper_actuator_ = mj_name2id(model, mjOBJ_ACTUATOR, "gripper_finger_joint");
    if (cube_ < 0 || table_ < 0 || reference_ < 0 || left_pad_ < 0 || right_pad_ < 0 ||
      model->geom_type[cube_] != mjGEOM_BOX || model->geom_type[table_] != mjGEOM_BOX)
    {
      RCLCPP_ERROR(node->get_logger(), "Pick scene requires cube and table boxes, pick_reference and both finger pads");
      return false;
    }
    if (weld_ < 0 || gripper_body_ < 0 || cube_body_ < 0 ||
      model->eq_type[weld_] != mjEQ_WELD || model->eq_objtype[weld_] != mjOBJ_BODY ||
      model->eq_obj1id[weld_] != gripper_body_ || model->eq_obj2id[weld_] != cube_body_ ||
      model->eq_active0[weld_])
    {
      RCLCPP_ERROR(node->get_logger(), "Pick scene requires an inactive pick_cube_grasp weld from arm_link6 to pick_cube_link");
      return false;
    }
    state_->cube_size = box_size(*model, cube_);
    state_->table_size = box_size(*model, table_);
    service_ = node->create_service<Observe>(
      "observe",
      [state = state_](const std::shared_ptr<Observe::Request>,
        std::shared_ptr<Observe::Response> response) {
        std::optional<Snapshot> snapshot;
        {
          std::lock_guard lock(state->mutex);
          snapshot = state->snapshot;
        }
        if (!snapshot || snapshot->generation != state->generation.load()) {
          response->message = "Waiting for a MuJoCo physics step";
          return;
        }
        response->cube_pose = snapshot->cube_pose;
        response->table_pose = snapshot->table_pose;
        response->cube_size = state->cube_size;
        response->table_size = state->table_size;
        response->held = snapshot->held;
        response->pad_contact = snapshot->pad_contact;
        response->success = true;
      });
    grasp_service_ = node->create_service<Grasp>(
      "grasp",
      [state = state_](std::shared_ptr<GraspService> service,
        std::shared_ptr<rmw_request_id_t> header, std::shared_ptr<Grasp::Request> request) {
        std::optional<GraspReply> reply;
        {
          std::lock_guard lock(state->mutex);
          const auto generation = state->generation.load();
          if (state->closed) {
            reply = GraspReply{false, "Pick scene is shutting down"};
          } else if (state->grasp) {
            reply = GraspReply{false, "Another grasp request is awaiting a physics step"};
          } else if (!request->data && state->snapshot &&
            state->snapshot->generation == generation && !state->snapshot->held)
          {
            reply = GraspReply{true, "Grasp assistance is already released"};
          } else {
            state->grasp = GraspRequest{
              header, Clock::now() + std::chrono::seconds(1), generation, request->data, {}, {}};
          }
        }
        if (reply) {
          send_grasp_reply(*service, *header, *reply);
        }
      });
    response_timer_ = node->create_wall_timer(
      std::chrono::milliseconds(10),
      [state = state_, weak_service = std::weak_ptr<GraspService>(grasp_service_)]() {
        std::optional<GraspRequest> completed;
        {
          std::lock_guard lock(state->mutex);
          if (!state->grasp || (state->grasp->generation == state->generation.load() &&
            !state->grasp->reply && Clock::now() < state->grasp->deadline))
          {
            return;
          }
          if (!state->grasp->reply) {
            grasp_expired(*state->grasp, state->generation.load(), Clock::now());
          }
          completed = std::move(state->grasp);
          state->grasp.reset();
        }
        if (auto service = weak_service.lock()) {
          send_grasp_reply(*service, *completed->header, *completed->reply);
        }
      });
    return true;
  }

  void pre_step(mjData * data) override
  {
    const bool pad_contact = both_pads_contact(*data);
    if (data->eq_active[weld_] && grasp_command_ && !pad_contact &&
      data->ctrl[gripper_actuator_] < *grasp_command_ - kGripperOpeningThreshold)
    {
      // Let the cube fall at the physical release point, even when the ROS
      // action has not yet finished opening the fingers.
      release_grasp(*data);
    }
    // Physics and ROS callbacks share only these snapshots and the pending request.
    // Never wait on a ROS callback or send a ROS response on the physics thread.
    std::unique_lock lock(state_->mutex, std::try_to_lock);
    if (!lock) {
      return;
    }
    const auto generation = state_->generation.load();
    record_snapshot(*data, generation, pad_contact);
    if (state_->grasp && !state_->grasp->reply) {
      apply_grasp_request(*data, *state_->grasp, generation);
      state_->snapshot->held = data->eq_active[weld_];
    }
  }

  void on_reset(mjData * data) override
  {
    release_grasp(*data);
    const auto generation = ++state_->generation;
    std::unique_lock lock(state_->mutex, std::try_to_lock);
    if (lock) {
      record_snapshot(*data, generation, both_pads_contact(*data));
    }
  }

  void cleanup() override
  {
    {
      std::lock_guard lock(state_->mutex);
      state_->closed = true;
      state_->grasp.reset();
    }
    response_timer_.reset();
    grasp_service_.reset();
    service_.reset();
  }

private:
  bool both_pads_contact(const mjData & data) const
  {
    bool left_contact = false;
    bool right_contact = false;
    for (int i = 0; i < data.ncon; ++i) {
      const auto & contact = data.contact[i];
      int other_geom = -1;
      if (contact.geom[0] == cube_) {
        other_geom = contact.geom[1];
      } else if (contact.geom[1] == cube_) {
        other_geom = contact.geom[0];
      }
      if (contact.efc_address < 0 || (other_geom != left_pad_ && other_geom != right_pad_)) {
        continue;
      }
      mjtNum force[6];
      mj_contactForce(model_, &data, i, force);
      if (force[0] <= 0.001) {
        continue;
      }
      left_contact |= other_geom == left_pad_;
      right_contact |= other_geom == right_pad_;
      if (left_contact && right_contact) {
        return true;
      }
    }
    return false;
  }

  void record_snapshot(const mjData & data, unsigned int generation, bool pad_contact)
  {
    state_->snapshot = Snapshot{relative_pose(data, cube_, reference_),
      relative_pose(data, table_, reference_), generation, static_cast<bool>(data.eq_active[weld_]),
      pad_contact};
  }

  void apply_grasp_request(mjData & data, GraspRequest & request, unsigned int generation)
  {
    if (grasp_expired(request, generation, Clock::now())) {
      return;
    }
    if (!request.engage) {
      release_grasp(data);
      request.reply = GraspReply{true, "Grasp assistance released"};
    } else if (data.eq_active[weld_]) {
      request.reply = GraspReply{true, "Grasp assistance is already active"};
    } else {
      if (!request.simulation_deadline) {
        request.simulation_deadline = data.time + 0.8;
      }
      if (data.time >= *request.simulation_deadline) {
        request.reply = GraspReply{false, "Both finger pads must exert force on the cube before grasp assistance can engage"};
      } else if (state_->snapshot->pad_contact) {
        engage_at_current_pose(data);
        request.reply = GraspReply{true, "Grasp assistance engaged"};
      }
    }
  }

  void engage_at_current_pose(mjData & data)
  {
    // Refresh body frames from the integrated qpos. The existing relative pose is
    // the weld target, so activation does not move the cube or reset its velocity.
    mj_kinematics(model_, &data);
    mjtNum * weld = model_->eq_data + mjNEQDATA * weld_;
    mju_zero3(weld);
    mjtNum offset[3];
    mju_sub3(offset, data.xpos + 3 * cube_body_, data.xpos + 3 * gripper_body_);
    mju_mulMatTVec(weld + 3, data.xmat + 9 * gripper_body_, offset, 3, 3);
    mjtNum inverse[4];
    mju_negQuat(inverse, data.xquat + 4 * gripper_body_);
    mju_mulQuat(weld + 6, inverse, data.xquat + 4 * cube_body_);
    weld[11] = 0;  // 4.x: preserve the authored weld target if mj_setConst is called.
    if (gripper_actuator_ >= 0) {
      grasp_command_ = data.ctrl[gripper_actuator_];
    }
    data.eq_active[weld_] = true;
  }

  void release_grasp(mjData & data)
  {
    data.eq_active[weld_] = false;
    grasp_command_.reset();
  }

  const mjModel * model_ = nullptr;
  int cube_ = -1;
  int table_ = -1;
  int reference_ = -1;
  int left_pad_ = -1;
  int right_pad_ = -1;
  int weld_ = -1;
  int gripper_body_ = -1;
  int cube_body_ = -1;
  int gripper_actuator_ = -1;
  std::optional<mjtNum> grasp_command_;
  std::shared_ptr<SceneState> state_ = std::make_shared<SceneState>();
  rclcpp::Service<Observe>::SharedPtr service_;
  GraspService::SharedPtr grasp_service_;
  rclcpp::TimerBase::SharedPtr response_timer_;
};
}  // namespace hsky_mujoco

PLUGINLIB_EXPORT_CLASS(
  hsky_mujoco::PickSceneObserver, mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
