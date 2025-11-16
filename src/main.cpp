#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "laserline/laser_feature_ros.h"

using namespace std;

int main(int argc, char** argv) {
  RCLCPP_DEBUG(rclcpp::get_logger("rclcpp"), "Starting laserline node.");

  rclcpp::init(argc, argv);

  rclcpp::NodeOptions options;
  auto node = std::make_shared<line_feature::LaserFeatureROS>(options);

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
