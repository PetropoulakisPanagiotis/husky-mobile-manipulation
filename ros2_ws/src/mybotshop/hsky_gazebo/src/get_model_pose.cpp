#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <ignition/transport/Node.hh>
#include <ignition/msgs/pose_v.pb.h>

class IgnToRosPoseBridge : public rclcpp::Node{
    public:
        explicit IgnToRosPoseBridge(const rclcpp::NodeOptions &options): Node("ign_to_ros_pose_bridge", options){   
            this->declare_parameter<std::string>("model_name", "brick_1");
            this->declare_parameter<std::string>("ign_world", "warehouse");
    
            this->get_parameter("model_name", model_name_);
            this->get_parameter("ign_world", ign_world_);

            std::string topic = model_name_ + "/pose"; 
            pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(topic, rclcpp::QoS(10));
            RCLCPP_INFO(this->get_logger(), "Publishing '%s' pose on [%s]", model_name_.c_str(), topic.c_str());

            std::string ign_topic = "/world/" + ign_world_ + "/pose/info";
            ign_node_.Subscribe(ign_topic, &IgnToRosPoseBridge::OnIgnPoses, this);
            RCLCPP_INFO(this->get_logger(), "Subscribed to Ignition topic [%s]", ign_topic.c_str());
        }

    private:
        void OnIgnPoses(const ignition::msgs::Pose_V &msg){
        for (const auto &e : msg.pose()) {
            if (e.name() != model_name_) continue;
      
            geometry_msgs::msg::PoseStamped out;
      
            out.header.stamp    = this->now();
      
            out.header.frame_id = "world"; // Assume model is w.r.t to world, else you have to adapt! Work mainly for boxes/objects
            out.pose.position.x    = e.position().x();
            out.pose.position.y    = e.position().y();
            out.pose.position.z    = e.position().z();
            out.pose.orientation.w = e.orientation().w();
            out.pose.orientation.x = e.orientation().x();
            out.pose.orientation.y = e.orientation().y();
            out.pose.orientation.z = e.orientation().z();
            pub_->publish(out);
            break;
        }
    }

    std::string model_name_;
    std::string ign_world_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_;
    ignition::transport::Node ign_node_;
};

int main(int argc, char **argv){
    rclcpp::init(argc, argv);
    auto node = std::make_shared<IgnToRosPoseBridge>(rclcpp::NodeOptions{});
    
    rclcpp::spin(node);
    rclcpp::shutdown();
    
    return 0;
}

