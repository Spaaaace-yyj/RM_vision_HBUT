#include <rclcpp/rclcpp.hpp>

#include "gimbal_handeye_calibration/calibrator_node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<gimbal_handeye_calibration::CalibratorNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
