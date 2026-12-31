// Copyright 2022 Chen Jun

#ifndef ARMOR_PROCESSOR__PROCESSOR_NODE_HPP_
#define ARMOR_PROCESSOR__PROCESSOR_NODE_HPP_

// ROS
#include <message_filters/subscriber.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_listener.h>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

// STD
#include <memory>
#include <string>
#include <vector>

#include "armor_tracker/tracker.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/target.hpp"
#include "auto_aim_interfaces/msg/tracker_info.hpp"
#include "auto_aim_interfaces/msg/debug_tracker.hpp"


namespace rm_auto_aim
{
class OutpostTracker;
using tf2_filter = tf2_ros::MessageFilter<auto_aim_interfaces::msg::Armors>;
class ArmorTrackerNode : public rclcpp::Node
{
public:
  explicit ArmorTrackerNode(const rclcpp::NodeOptions & options);

private:
  void armorsCallback(const auto_aim_interfaces::msg::Armors::SharedPtr armors_ptr);

  void publishMarkers(const auto_aim_interfaces::msg::Target & target_msg);

  // 前哨站的固定频率传播与发布。检测回调只负责融合，时序和检测解耦，
  // 免得检测断一下框就停一下。
  void outpostTimerCallback();

  // 2027 新装甲（点阵屏）：固定频率把 EKF 状态外推到当前时刻并发布，
  // 检测回调只做融合（低帧率/图像延迟下也能连续给出准确瞄准点）。
  void newArmorTimerCallback();
  void applyNewArmorMode(bool on);
  // 最近一次 Armors 消息的图像时间戳 [s]，供定时器算"图像→现在"年龄。
  // 用 double 而不是 rclcpp::Time，避免 header 构造的 Time 与 now() 时钟类型不一致。
  double last_armor_stamp_sec_ = 0.0;

  double computeQr(double vyaw);

  // Maximum allowable armor distance in the XOY plane
  double max_armor_distance_;

  // The time when the last message was received
  rclcpp::Time last_time_;

  // 前哨站专用：固定频率的传播定时器和上一次传播的时刻
  rclcpp::TimerBase::SharedPtr outpost_timer_;
  rclcpp::Time last_propagate_time_;
  rclcpp::Time last_outpost_init_;   // 上次重新初始化的时刻，用来限频
  int marker_tick_ = 0;              // 标记降频用的计数
  double dt_;

  // Armor tracker
  double s2qxyz_, s2qyaw_, s2qr_, s2q_vyaw_;
  double p_coord_, p_yaw_, p_r_;

  double r_xyz_factor, r_yaw, r_v_yaw;
  double lost_time_thres_;
  std::unique_ptr<Tracker> tracker_;

  // 前哨站专用跟踪器（常驻创建，运行中可切换；outpost_mode=true 时使用）
  bool outpost_mode_ = false;
  std::unique_ptr<OutpostTracker> outpost_tracker_;

  // ===== 2027 新装甲（点阵屏）跟踪 =====
  bool new_armor_mode_ = false;
  bool sim_new_armor_enabled_ = false;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sim_new_armor_sub_;
  // 基础（旧四板）跟踪参数，切回旧模式时恢复
  double base_max_match_distance_ = 0.15;
  double base_max_match_yaw_diff_ = 1.0;
  int base_tracking_thres_ = 5;
  double base_s2qxyz_ = 100.0;
  double base_s2qyaw_ = 400.0;
  // 新装甲专用参数
  double new_armor_match_distance_ = 0.40;
  double new_armor_match_yaw_diff_ = 1.2;
  int new_armor_tracking_thres_ = 1;
  double new_armor_lost_time_thres_ = 0.8;
  double new_armor_fixed_radius_ = 0.2;
  double new_armor_r_azimuth_ = 3e-4;
  double new_armor_r_pitch_ = 5e-4;
  double new_armor_r_distance_base_ = 0.05;
  double new_armor_r_yaw_base_ = 0.03;
  double new_armor_robust_range_gate_ = 0.20;
  double new_armor_robust_yaw_gate_ = 0.50;
  double new_armor_robust_pos_gate_ = 0.15;
  double new_armor_robust_lateral_gate_ = 0.15;
  double new_armor_min_detect_time_ = 0.7;
  double new_armor_q_xyz_ = -1.0;
  double new_armor_q_yaw_ = -1.0;
  // 重装大弹丸前哨站模式（默认 false）：为 true 时未锁定转向也下发圆心/相位供云台提前预瞄。
  // 默认 false 时 outpostTimerCallback 行为与原来完全一致。
  bool outpost_heavy_mode_ = false;

  // 跟随仿真器的靶标开关：只勾一个时切换跟踪模式，两个都勾/都不勾则保持原模式。
  void applyTargetMode(bool armor_on, bool outpost_on);
  bool sim_armor_enabled_ = true;
  bool sim_outpost_enabled_ = false;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sim_armor_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sim_outpost_sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;

  // Subscriber with tf2 message_filter
  std::string target_frame_;
  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf2_listener_;
  message_filters::Subscriber<auto_aim_interfaces::msg::Armors> armors_sub_;
  std::shared_ptr<tf2_filter> tf2_filter_;

  // Tracker info publisher
  rclcpp::Publisher<auto_aim_interfaces::msg::TrackerInfo>::SharedPtr info_pub_;

  // Publisher
  rclcpp::Publisher<auto_aim_interfaces::msg::Target>::SharedPtr target_pub_;

  // Visualization marker publisher
  visualization_msgs::msg::Marker position_marker_;
  visualization_msgs::msg::Marker linear_v_marker_;
  visualization_msgs::msg::Marker angular_v_marker_;
  visualization_msgs::msg::Marker armor_marker_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  
  //debug
  rclcpp::Publisher<auto_aim_interfaces::msg::DebugTracker>::SharedPtr debug_tracker_pub_;

};

}  // namespace rm_auto_aim

#endif  // ARMOR_PROCESSOR__PROCESSOR_NODE_HPP_
