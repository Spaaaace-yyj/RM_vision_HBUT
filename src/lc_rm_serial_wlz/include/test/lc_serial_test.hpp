#ifndef LC_SERIAL_TEST_HPP
#define LC_SERIAL_TEST_HPP

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// ROS 2
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <auto_aim_interfaces/msg/gimbal_control.hpp>
#include <auto_aim_interfaces/msg/gimbal_feed.hpp>
//nav2折叠请求消息
#include <lc_passage_msgs/msg/deformation_command.hpp>
#include <lc_passage_msgs/msg/deformation_feedback.hpp>

// serial_driver
#include <serial_driver/serial_driver.hpp>

// 协议层
#include "lc_rm_serial_wlz/include/test/protocol.hpp"
#include "lc_rm_serial_wlz/include/test/serial_process.hpp"

#include <chrono>

namespace lc_serial
{
    class LcSerialTestNode : public rclcpp::Node
    {
    public:
        explicit LcSerialTestNode(const rclcpp::NodeOptions& options);
        ~LcSerialTestNode() override;

    private:
        // ---------------- ROS 回调 ----------------
        void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg);
        void onGimbalControl(
            const auto_aim_interfaces::msg::GimbalControl::SharedPtr msg);

        void onGimbalFoldDebug(const std_msgs::msg::Bool::SharedPtr msg);

        void onNav2ModeRequest(const lc_passage_msgs::msg::DeformationCommand::SharedPtr msg);

        // ---------------- 收发 ----------------
        void sendLoop();
        void receiveLoop();

        // ---------------- 串口 ----------------
        bool openPort();
        void closePort();

    private:
        // 串口设备
        std::string device_name_{"/dev/ttyACM0"};

        std::unique_ptr<drivers::common::IoContext> owned_ctx_;
        std::unique_ptr<drivers::serial_driver::SerialDriver> serial_driver_;
        std::unique_ptr<drivers::serial_driver::SerialPortConfig> device_config_;

        std::atomic<bool> running_{false};
        std::thread receive_thread_;
        std::vector<uint8_t> rx_buffer_;

        //锁
        std::mutex serial_mutex_; //保护串口 open/close/send
        std::mutex data_mutex_; //保护tx_data_/tx_cmd_id_/rx_frame_

        //协议数据
        TxData tx_data_{};
        uint16_t chassis_cmd_ = 0;
        uint16_t gimbal_cmd_ = 0;
        uint16_t shoot_cmd_ = 0;
        uint16_t gimbal_fold_cmd_ = 0;
        RxData rx_frame_{};
        std::chrono::steady_clock::time_point last_cmd_vel_time_;
        std::chrono::steady_clock::time_point last_gimbal_control_time_;

        //ros接口
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
        rclcpp::Subscription<auto_aim_interfaces::msg::GimbalControl>::SharedPtr
        gimbal_control_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr gimbal_fold_debug_sub_;
        //导航折叠动作请求订阅
        rclcpp::Subscription<lc_passage_msgs::msg::DeformationCommand>::SharedPtr nav2_mode_request_sub_;
        //导航折叠动作请求执行反馈发布
        rclcpp::Publisher<lc_passage_msgs::msg::DeformationFeedback>::SharedPtr nav2_mode_request_feedback_pub_;

        rclcpp::Publisher<auto_aim_interfaces::msg::GimbalFeed>::SharedPtr
        gimbal_feed_pub_;
        rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
        rclcpp::TimerBase::SharedPtr serial_timer_;

        //方向反转参数
        bool send_reverse_pitch_ = false;
        bool send_reverse_yaw_ = true;
        bool recv_reverse_pitch_ = false;
        bool recv_reverse_yaw_ = false;
        bool recv_tf_reverse_pitch_ = true;
        bool recv_tf_reverse_yaw_ = false;


    };
}

#endif  // LC_SERIAL_TEST_HPP
