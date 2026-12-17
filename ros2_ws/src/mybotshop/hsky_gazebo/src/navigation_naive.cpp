#include <memory>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

using namespace std::chrono_literals;

static const rclcpp::Logger LOGGER = rclcpp::get_logger("nav_naive");

class NavNaive: public rclcpp::Node{
    public:

        explicit NavNaive(const rclcpp::NodeOptions& node_options): Node("NavNaive"), node_options_(node_options){}

        void demo(){
            cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/husky/cmd_vel", 10);
            nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, 
                                                                       "/husky/navigate_to_pose");
            nav_client_->wait_for_action_server();

            double target_x = -1.0, target_y = 0.0;

            bool success = send_goal_and_wait(target_x, target_y);
            
            geometry_msgs::msg::Twist stop = geometry_msgs::msg::Twist();
            stop.linear.x = 0.0;
            stop.linear.y = 0.0;
            stop.angular.z = 0.0;

            if(success){
                RCLCPP_INFO(LOGGER, "Reached (%.2f, %.2f)", target_x, target_y);
            }
            else{
                RCLCPP_INFO(LOGGER, "Failed to reach (%.2f, %.2f)", target_x, target_y);
                nav_client_->async_cancel_all_goals();
                cmd_vel_pub_->publish(stop);
            }

            target_x = -1.5;
            target_y = -1.0;

            success = send_goal_and_wait(target_x, target_y);

            if(success){
                RCLCPP_INFO(LOGGER, "Reached (%.2f, %.2f)", target_x, target_y);
            }
            else{
                RCLCPP_INFO(LOGGER, "Failed to reach (%.2f, %.2f)", target_x, target_y);
            }

            target_x = 1.90;
            target_y = -1.65;

            success = send_goal_and_wait(target_x, target_y);

            if(success){
                RCLCPP_INFO(LOGGER, "Reached (%.2f, %.2f)", target_x, target_y);
            }
            else{
                RCLCPP_INFO(LOGGER, "Failed to reach (%.2f, %.2f)", target_x, target_y);
            }

            rclcpp::shutdown();
        }

    private:
        rclcpp::NodeOptions node_options_; 
        rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

        bool send_goal_and_wait(double x, double y){
            NavigateToPose::Goal goal;

            goal.pose.header.frame_id = "map";
            goal.pose.header.stamp = now();
            goal.pose.pose.position.x = x;
            goal.pose.pose.position.y = y;
            goal.pose.pose.orientation.w = 1.0;

            rclcpp_action::Client<NavigateToPose>::SendGoalOptions send_opts{};
            std::shared_future<GoalHandle::SharedPtr> goal_handle_future =
                nav_client_->async_send_goal(goal, send_opts);

            if (rclcpp::spin_until_future_complete(this->get_node_base_interface(), goal_handle_future, 2s) != rclcpp::FutureReturnCode::SUCCESS){
                RCLCPP_ERROR(LOGGER, "Failed to send goal");
                return false;
            }
            GoalHandle::SharedPtr goal_handle = goal_handle_future.get();
            if(!goal_handle){
                RCLCPP_ERROR(LOGGER, "Goal was rejected");
                return false;
            }

            std::shared_future<GoalHandle::WrappedResult> result_future = nav_client_->async_get_result(goal_handle);
            if(rclcpp::spin_until_future_complete(this->get_node_base_interface(), result_future, 180s) != rclcpp::FutureReturnCode::SUCCESS){
                RCLCPP_ERROR(LOGGER, "Failed to get result");
                return false;
            }
            GoalHandle::WrappedResult wrapped = result_future.get();
            return wrapped.code == rclcpp_action::ResultCode::SUCCEEDED;
        }
};

int main(int argc, char** argv){
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions node_options;

    node_options.automatically_declare_parameters_from_overrides(true);

    std::shared_ptr<NavNaive> navNaive = std::make_shared<NavNaive>(node_options);

    navNaive->demo();

    return 0;
}


