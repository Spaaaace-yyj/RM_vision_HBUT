// Copyright 2022 Chen Jun
// Licensed under the MIT License.

#ifndef ARMOR_DETECTOR__DETECTOR_NODE_HPP_
#define ARMOR_DETECTOR__DETECTOR_NODE_HPP_

// ROS
#include <camera_info_manager/camera_info_manager.hpp>
#include <image_transport/image_transport.hpp>
#include <image_transport/publisher.hpp>
#include <image_transport/subscriber_filter.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <message_filters/subscriber.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_listener.h>

// STD
#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#ifdef ARMOR_DETECTOR_WITH_CAMERA
// MindVision 相机 SDK（内嵌相机模式：SDK 出图直接进检测，跳过 ROS 话题）
#include <CameraApi.h>
#endif

#include "armor_detector/detector.hpp"
#include "armor_detector/new_armor_detector.hpp"
#include "armor_detector/number_classifier.hpp"
#include "armor_detector/pnp_solver.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"

namespace rm_auto_aim
{
class OutpostDetector;

class ArmorDetectorNode : public rclcpp::Node
{
public:
  ArmorDetectorNode(const rclcpp::NodeOptions & options);
  ~ArmorDetectorNode() override;

private:
  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg);

  // 内嵌相机模式（use_embedded_camera:=true）：
  // 单独起一个采集线程从 SDK 取图，拼成 Image 消息后直接调 imageCallback，
  // 识别逻辑（detectArmors / PnP / 发布）完全复用，一行不改。
  void initEmbeddedCamera();
  void captureLoop();

  std::unique_ptr<Detector> initDetector();
  std::vector<Armor> detectArmors(const sensor_msgs::msg::Image::ConstSharedPtr & img_msg);

  void createDebugPublishers();
  void destroyDebugPublishers();

  void publishMarkers();

  //tf
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // Armor Detector
  std::unique_ptr<Detector> detector_;

  // 前哨站检测器（常驻创建，运行中可切换；outpost_mode=true 时使用）
  bool outpost_mode_ = false;
  std::unique_ptr<OutpostDetector> outpost_detector_;

  // 2027 新装甲板（点阵屏）检测模式：new_armor_mode=true 时使用。
  // 默认 false，不影响旧四板/前哨站行为。
  bool new_armor_mode_ = false;
  std::unique_ptr<NewArmorDetector> new_armor_detector_;
  double new_armor_width_mm_ = 112.4;
  double new_armor_height_mm_ = 99.6;
  std::unique_ptr<NewArmorDetector> initNewArmorDetector();
  std::unique_ptr<PnPSolver> makePnPSolver(
    const std::array<double, 9> & camera_matrix,
    const std::vector<double> & distortion_coefficients);

  // 跟随仿真器的靶标开关：
  //   /sim/new_armor_enabled=true  -> 新装甲模式（优先于旧四板；与旧四板同时勾选时打日志）
  //   /sim/armor_enabled=true 且前哨站关 -> 旧四板模式
  //   /sim/outpost_enabled=true 且旧四板关 -> 前哨站模式
  //   都不勾/同时勾 -> 保持当前模式
  // 注意 /sim/armor_enabled = 旧四板 || 新四板，不能单独用它判断旧四板。
  void applyTargetMode(bool armor_on, bool outpost_on, bool new_armor_on);
  void ensureResultImagePublisher();
  bool sim_armor_enabled_ = true;
  bool sim_outpost_enabled_ = false;
  bool sim_new_armor_enabled_ = false;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sim_armor_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sim_outpost_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sim_new_armor_sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

  // Detected armors publisher
  auto_aim_interfaces::msg::Armors armors_msg_;
  rclcpp::Publisher<auto_aim_interfaces::msg::Armors>::SharedPtr armors_pub_;

  // Visualization marker publisher
  visualization_msgs::msg::Marker armor_marker_;
  visualization_msgs::msg::Marker text_marker_;
  visualization_msgs::msg::MarkerArray marker_array_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

  // Camera info part
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
  cv::Point2f cam_center_;
  std::shared_ptr<sensor_msgs::msg::CameraInfo> cam_info_;

  std::unique_ptr<PnPSolver> pnp_solver_;

  // Image subscrpition
  std::shared_ptr<image_transport::Subscriber> img_sub_;

  // Debug information
  bool debug_;
  std::shared_ptr<rclcpp::ParameterEventHandler> debug_param_sub_;
  std::shared_ptr<rclcpp::ParameterCallbackHandle> debug_cb_handle_;
  rclcpp::Publisher<auto_aim_interfaces::msg::DebugLights>::SharedPtr lights_data_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::DebugArmors>::SharedPtr armors_data_pub_;
  image_transport::Publisher binary_img_pub_;
  image_transport::Publisher number_img_pub_;
  image_transport::Publisher result_img_pub_;

  // 录制视频
  bool is_record_;
  cv::VideoWriter video_writer_;

  // ===== 内嵌相机模式（可选）=====
  bool use_embedded_camera_ = false;
#ifdef ARMOR_DETECTOR_WITH_CAMERA
  int h_camera_ = -1;
  tSdkFrameHead frame_info_{};
  tSdkCameraCapbility capability_{};
  uint8_t * pby_buffer_ = nullptr;
  bool flip_image_ = false;
  std::thread capture_thread_;
  std::atomic<bool> camera_running_{false};

  // 内嵌模式没有 mv_camera 发 /camera_info，自己加载内参并转发给下游
  std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_pub_;
#endif
};

}  // namespace rm_auto_aim

#endif  // ARMOR_DETECTOR__DETECTOR_NODE_HPP_
