#include <chrono>
#include <condition_variable>
#include <mutex>
#include <sstream>
#include <string>

#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Collision.hh>
#include <ignition/gazebo/components/DetachableJoint.hh>
#include <ignition/gazebo/components/Geometry.hh>
#include <ignition/gazebo/components/Link.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include <ignition/msgs/Utility.hh>
#include <ignition/msgs/param.pb.h>
#include <ignition/msgs/stringmsg.pb.h>
#include <ignition/math/OrientedBox.hh>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>
#include <sdf/Box.hh>
#include <sdf/Frame.hh>

namespace sim = ignition::gazebo;
namespace comps = sim::components;
namespace msgs = ignition::msgs;

class DynamicLinkPlugin : public sim::System, public sim::ISystemConfigure,
                          public sim::ISystemPreUpdate {
public:
    void Configure(const sim::Entity &, const std::shared_ptr<const sdf::Element> &sdf,
                   sim::EntityComponentManager &, sim::EventManager &) override {
        graspFrame_ = sdf->Get<std::string>("grasp_frame", "").first;
        node_.Advertise("/link_cmd", &DynamicLinkPlugin::OnRequest, this);
        node_.Advertise("/observe_pick_scene", &DynamicLinkPlugin::OnObserve, this);
    }

    void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!pending_ || pending_->done || info.paused) return;
        // Removing a model also removes its links, even if a joint entity
        // survived. A recreated model with the same name has different IDs.
        if (joint_ != sim::kNullEntity) {
            const auto *joint = ecm.Component<comps::DetachableJoint>(joint_);
            if (!joint || !ecm.Component<comps::Link>(joint->Data().parentLink) ||
                          !ecm.Component<comps::Link>(joint->Data().childLink)) {
                if (joint) ecm.RequestRemoveEntity(joint_);
                joint_ = sim::kNullEntity;
            }
        }
        pending_->result = pending_->scene ? ObserveScene(pending_->request, ecm, *pending_->scene)
                                          : Apply(pending_->request, ecm);
        pending_->done = true;
        ready_.notify_all();
    }

private:
    struct Command {
        std::string request;
        msgs::Param *scene;
        std::string result;
        bool done = false;
    };

    std::string WaitForStep(Command &command) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (pending_) return "Another request is in progress";
        pending_ = &command;
        bool applied = ready_.wait_for(lock, std::chrono::seconds(2), [&]{ return command.done; });
        pending_ = nullptr;
        return applied ? command.result : "No simulation step received";
    }

    bool OnRequest(const msgs::StringMsg &req, msgs::StringMsg &res) {
        Command command{req.data(), nullptr, ""};
        res.set_data(WaitForStep(command));
        return true;
    }

    bool OnObserve(const msgs::StringMsg &robot, msgs::Param &scene) {
        Command observation{robot.data(), &scene, ""};
        auto result = WaitForStep(observation);
        (*scene.mutable_params())["result"].set_string_value(result);
        return true;
    }

    // Fixed-joint lumping turns URDF frames into SDF frames. Resolve the
    // frame against its retained physical link, then use that link's live pose.
    static sim::Entity WorldFrame(const sim::EntityComponentManager &ecm, sim::Entity model,
                           const std::string &name, ignition::math::Pose3d &pose) {
        const auto link = ecm.EntityByComponents(comps::ParentEntity(model), comps::Name(name), comps::Link());
        if (link != sim::kNullEntity) {
            pose = sim::worldPose(link, ecm);
            return link;
        }
        const auto *dom = ecm.Component<comps::ModelSdf>(model);
        const auto *frame = dom ? dom->Data().FrameByName(name) : nullptr;
        std::string body;
        ignition::math::Pose3d offset;
        if (!frame || !frame->ResolveAttachedToBody(body).empty() ||
                      !frame->SemanticPose().Resolve(offset, body).empty()) return sim::kNullEntity;
        const auto bodyEntity = ecm.EntityByComponents(comps::ParentEntity(model), comps::Name(body), comps::Link());
        if (bodyEntity == sim::kNullEntity) return sim::kNullEntity;
        pose = sim::worldPose(bodyEntity, ecm) * offset;
        return bodyEntity;
    }

    std::string ObserveScene(const std::string &robot, const sim::EntityComponentManager &ecm,
                             msgs::Param &out) const {
        const auto robotModel = ecm.EntityByComponents(comps::Model(), comps::Name(robot));
        ignition::math::Pose3d arm;
        if (WorldFrame(ecm, robotModel, "arm_link_base", arm) == sim::kNullEntity)
            return "Cannot locate arm_link_base on robot " + robot;
        const auto *joint = ecm.Component<comps::DetachableJoint>(joint_);
        for (const auto &object : {std::string("pick_cube"), std::string("work_surface")}) {
            const auto model = ecm.EntityByComponents(comps::Model(), comps::Name(object));
            const bool cube = object == "pick_cube";
            const std::string key = cube ? "cube" : "table";
            const auto link = ecm.EntityByComponents(comps::ParentEntity(model), comps::Link(),
                                                     comps::Name(cube ? "pick_cube_link" : "table"));
            const auto collision = ecm.EntityByComponents(comps::ParentEntity(link), comps::Collision());
            const auto *geometry = ecm.Component<comps::Geometry>(collision);
            const auto *box = geometry ? geometry->Data().BoxShape() : nullptr;
            if (!box) return "Missing box collision for " + object;
            auto &values = *out.mutable_params();
            msgs::Set(values[key + "_pose"].mutable_pose3d_value(), arm.Inverse() * sim::worldPose(collision, ecm));
            msgs::Set(values[key + "_size"].mutable_vector3d_value(), box->Size());
            if (cube) {
                if (joint) {
                    ignition::math::Pose3d tcp;
                    const auto wrist = WorldFrame(ecm, robotModel, graspFrame_, tcp);
                    if (wrist != joint->Data().parentLink || link != joint->Data().childLink)
                        return "A different grasp is active: " +
                            ecm.Component<comps::Name>(joint->Data().parentLink)->Data() + " -> " +
                            ecm.Component<comps::Name>(joint->Data().childLink)->Data();
                }
                values["held"].set_bool_value(joint != nullptr);
            }
        }
        return "ok";
    }

    std::string Apply(const std::string &command, sim::EntityComponentManager &ecm) {
        std::istringstream stream(command);
        std::string action, parent, child, extra;
        if (!(stream >> action >> parent >> child) || stream >> extra ||
            (action != "link" && action != "unlink") || parent == child) {
            return "Expected link|unlink <parent-link> <child-link>";
        }
        const auto parentEntity = ecm.EntityByComponents(comps::Name(parent), comps::Link());
        const auto childEntity = ecm.EntityByComponents(comps::Name(child), comps::Link());
        if (joint_ != sim::kNullEntity) {
            const auto &joint = ecm.Component<comps::DetachableJoint>(joint_)->Data();
            if (joint.parentLink != parentEntity || joint.childLink != childEntity) return "A different grasp is active";
            if (action == "unlink") {
                ecm.RequestRemoveEntity(joint_);
                joint_ = sim::kNullEntity;
            }
            return "ok";
        }
        if (action == "unlink") return "ok";
        if (parentEntity == sim::kNullEntity || childEntity == sim::kNullEntity)
            return "Could not find link pair " + parent + " and " + child;
        if (!graspFrame_.empty()) {
            ignition::math::Pose3d tcp;
            if (WorldFrame(ecm, ecm.ParentEntity(parentEntity), graspFrame_, tcp) == sim::kNullEntity)
                return "Cannot locate grasp frame " + graspFrame_;
            const auto collision = ecm.EntityByComponents(comps::ParentEntity(childEntity), comps::Collision());
            const auto *geometry = ecm.Component<comps::Geometry>(collision);
            const auto *box = geometry ? geometry->Data().BoxShape() : nullptr;
            if (!box) return "Missing graspable box collision on " + child;
            const ignition::math::OrientedBoxd bounds(box->Size(), sim::worldPose(collision, ecm));
            if (!bounds.Contains(tcp.Pos())) return "The grasp point is outside the object's collision box";
        }
        joint_ = ecm.CreateEntity();
        ecm.CreateComponent(joint_, comps::DetachableJoint({parentEntity, childEntity, "fixed"}));
        return "ok";
    }

    std::mutex mutex_;
    std::condition_variable ready_;
    Command *pending_{nullptr};
    sim::Entity joint_{sim::kNullEntity};
    std::string graspFrame_;
    ignition::transport::Node node_;
};

IGNITION_ADD_PLUGIN(DynamicLinkPlugin, sim::System,
                    DynamicLinkPlugin::ISystemConfigure, DynamicLinkPlugin::ISystemPreUpdate)
