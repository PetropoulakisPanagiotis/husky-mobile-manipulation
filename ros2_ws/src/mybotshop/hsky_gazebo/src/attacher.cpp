#include <functional>
#include <memory>
#include <string>

#include <ignition/msgs/param.pb.h>
#include <ignition/msgs/stringmsg.pb.h>
#include <ignition/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <ros_gz_bridge/convert/geometry_msgs.hpp>

#include "hsky_gazebo/srv/link_cmd.hpp"
#include "hsky_sim_interfaces/srv/observe_pick_scene.hpp"

using LinkCmd = hsky_gazebo::srv::LinkCmd;

using ObservePickScene = hsky_sim_interfaces::srv::ObservePickScene;

class Attacher : public rclcpp::Node {
public:
    Attacher() : Node("attacher_node") {
        service_ = create_service<LinkCmd>("link_cmd_srv", std::bind(
            &Attacher::Apply, this, std::placeholders::_1, std::placeholders::_2));
        observer_ = create_service<ObservePickScene>("observe_pick_scene", std::bind(
            &Attacher::Observe, this, std::placeholders::_1, std::placeholders::_2));
    }

private:
    void Apply(const std::shared_ptr<LinkCmd::Request> request,
               std::shared_ptr<LinkCmd::Response> response) {
        ignition::msgs::StringMsg command, reply;
        command.set_data(request->cmd + " " + request->parent + " " + request->child);
        bool serviced = false;
        if (!transport_.Request("/link_cmd", command, 3000, reply, serviced) || !serviced) {
            response->success = false;
            response->outcome_unknown = true;
            response->message = "Gazebo grasp plugin did not respond";
            return;
        }
        response->success = reply.data() == "ok";
        response->message = reply.data();
    }

    void Observe(const std::shared_ptr<ObservePickScene::Request>,
                 std::shared_ptr<ObservePickScene::Response> response) {
        ignition::msgs::StringMsg robot;
        std::string ns = get_namespace();
        robot.set_data((ns == "/" ? "" : ns.substr(1) + "/") + "robot");
        ignition::msgs::Param scene;
        bool serviced = false;
        if (!transport_.Request("/observe_pick_scene", robot, 3000, scene, serviced) || !serviced) {
            response->message = "Gazebo did not return the pick scene";
            return;
        }
        const auto &values = scene.params();
        response->message = values.at("result").string_value();
        if (response->message != "ok") return;
        ros_gz_bridge::convert_gz_to_ros(values.at("cube_pose").pose3d_value(), response->cube_pose);
        ros_gz_bridge::convert_gz_to_ros(values.at("cube_size").vector3d_value(), response->cube_size);
        ros_gz_bridge::convert_gz_to_ros(values.at("table_pose").pose3d_value(), response->table_pose);
        ros_gz_bridge::convert_gz_to_ros(values.at("table_size").vector3d_value(), response->table_size);
        response->held = values.at("held").bool_value();
        response->pad_contact = false;  // Fortress reports the fixed joint, without pad forces.
        response->success = true;
    }

    rclcpp::Service<ObservePickScene>::SharedPtr observer_;
    ignition::transport::Node transport_;
    rclcpp::Service<LinkCmd>::SharedPtr service_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Attacher>());
    rclcpp::shutdown();
    return 0;
}
