#ifndef ENERGY_ME_NODE_HPP
#define ENERGY_ME_NODE_HPP

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include <opencv2/opencv.hpp>
#include "gimbal_controller/energy_me.hpp"
#include "gimbal_controller/jiesuan_RK4.hpp"

struct yaw_pitch{
    double yaw;
    double pitch;
}

class EnVisionNode : public rclcpp::Node
{
public:
    EnVisionNode();
    ~EnVisionNode();

private:
    // ---- 发布者 ----
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr yaw_pitch_pub_;

    // ---- 定时器 ----
    rclcpp::TimerBase::SharedPtr timer_;

    // ---- 相机 ----
    cv::VideoCapture cap;

  
    RuneTracker tracker;

    // ---- TF2 ----
    std::unique_ptr<tf2_ros::Buffer>            tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_bc_;
    std::shared_ptr<tf2_ros::TransformBroadcaster>       dyn_bc_;   // 可选

    // ---- 纯逻辑 ----
    std::unique_ptr<EnVision> vision_;
    int team_ = 0;
    
    // ---- 方法 ----
    void vision_logic();
    void publish_static_cam_gim();
    bool transform_cam_gim(const cv::Point3f& P_cam,
                         cv::Point3f& P_gimbal,
                         double stamp_sec);
    void publish_dynamic_gim_base();                        // 发动态 TF
    bool transform_gim_base(const cv::Point3f& P_gimbal,    // 查 TF 转换
                            cv::Point3f& P_base,
                            double stamp_t);

    //订阅端
    double gimbal_yaw_   = 0.0;
    double gimbal_pitch_ = 0.0;
    rclcpp::Subscription<auto_aim_interfaces::msg::GimbalFeed>::SharedPtr gimbal_feed_sub_;
};

#endif