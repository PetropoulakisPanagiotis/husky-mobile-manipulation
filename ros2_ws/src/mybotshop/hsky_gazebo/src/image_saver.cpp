// src/image_saver.cpp

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

class ImageSaver : public rclcpp::Node {
public:
  ImageSaver()
  : Node("image_saver")
  {
    sub_ = create_subscription<sensor_msgs::msg::Image>(
      "/husky/wrist_camera/color/image",
      10,
      std::bind(&ImageSaver::imageCallback, this, std::placeholders::_1)
    );
  }

private:
  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
    try {
      // Convert ROS Image → OpenCV Mat (BGR8)
      cv::Mat img = cv_bridge::toCvCopy(msg, "bgr8")->image;
      // Write PNG
      std::string path = "/tmp/camera_snapshot.png";
      if (cv::imwrite(path, img)) {
        RCLCPP_INFO(get_logger(), "Saved image to %s", path.c_str());
      } else {
        RCLCPP_ERROR(get_logger(), "Failed to write %s", path.c_str());
      }
    } catch (const cv_bridge::Exception &e) {
      RCLCPP_ERROR(get_logger(), "cv_bridge error: %s", e.what());
    }
    // Shutdown after first image
    rclcpp::shutdown();
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImageSaver>());
  return 0;
}
