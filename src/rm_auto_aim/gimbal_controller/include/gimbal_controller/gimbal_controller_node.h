//
// Created by spaaaaace on 2026/2/17.
//

#ifndef BUILD_GIMBAL_CONTROLLER_NODE_H
#define BUILD_GIMBAL_CONTROLLER_NODE_H

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

//Ros2
#include <rclcpp/rclcpp.hpp>
//Interface
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "auto_aim_interfaces/msg/gimbal_control.hpp"
#include "auto_aim_interfaces/msg/target.hpp"
#include "auto_aim_interfaces/msg/debug_controller.hpp"
#include "auto_aim_interfaces/msg/gimbal_feed.hpp"
//mujoco sim msg interface
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

#include "coordsolver.h"
#include "sinScanner.h"

#include "axis_tiny_mpc.h"
#include "gimbal_controller/heavy_outpost_planner.hpp"

struct BulletPitchResult
{
    bool success = false;
    double pitch = 0.0; // rad，抬头为正
    double fly_time = 0.0; // s
};

static BulletPitchResult calcBallisticPitch(
    double bullet_speed, // 子弹速度，m/s
    double horizontal_dist, // 水平距离 sqrt(x*x + y*y)，m
    double height, // 目标高度 z，m
    double g = 9.7833) // 重力加速度
{
    BulletPitchResult result;

    if (!std::isfinite(bullet_speed) ||
        !std::isfinite(horizontal_dist) ||
        !std::isfinite(height) ||
        bullet_speed <= 1e-6 ||
        horizontal_dist <= 1e-6)
    {
        return result;
    }

    const double v0 = bullet_speed;
    const double d = horizontal_dist;
    const double h = height;

    // 弹道方程：
    // h = d * tan(theta) - g * d^2 / (2 * v0^2 * cos^2(theta))
    //
    // 令 T = tan(theta)
    // cos^2(theta) = 1 / (1 + T^2)
    //
    // 可化为：
    // a*T^2 - d*T + (a + h) = 0
    //
    // 其中：
    // a = g*d^2 / (2*v0^2)

    const double a = g * d * d / (2.0 * v0 * v0);
    const double b = -d;
    const double c = a + h;

    const double delta = b * b - 4.0 * a * c;

    if (delta < 0.0)
    {
        // 当前弹速、距离、高度下理论无解
        return result;
    }

    const double sqrt_delta = std::sqrt(delta);

    const double tan_pitch_1 = (-b + sqrt_delta) / (2.0 * a);
    const double tan_pitch_2 = (-b - sqrt_delta) / (2.0 * a);

    const double pitch_1 = std::atan(tan_pitch_1);
    const double pitch_2 = std::atan(tan_pitch_2);

    const double cos_1 = std::cos(pitch_1);
    const double cos_2 = std::cos(pitch_2);

    if (std::fabs(cos_1) <= 1e-6 || std::fabs(cos_2) <= 1e-6)
    {
        return result;
    }

    const double fly_time_1 = d / (v0 * cos_1);
    const double fly_time_2 = d / (v0 * cos_2);

    if (!std::isfinite(fly_time_1) || !std::isfinite(fly_time_2) ||
        fly_time_1 <= 0.0 || fly_time_2 <= 0.0)
    {
        return result;
    }

    // 选择飞行时间更短的低抛解
    if (fly_time_1 < fly_time_2)
    {
        result.pitch = pitch_1;
        result.fly_time = fly_time_1;
    }
    else
    {
        result.pitch = pitch_2;
        result.fly_time = fly_time_2;
    }

    result.success = true;
    return result;
}

class GimbalControllerNode : public rclcpp::Node
{
public:
    GimbalControllerNode();

private:
    struct AimReference
    {
        double yaw = 0.0;
        double pitch = 0.0;
        double pitch_gain = 0.0;
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        int armor_index = 0;
        double min_yaw = 0.0;
    };

    void TargetCallback(auto_aim_interfaces::msg::Target::SharedPtr msg);

    void GimbalFeedCallback(auto_aim_interfaces::msg::GimbalFeed::SharedPtr msg);

    void SimGimbalPitchCallback(std_msgs::msg::Float64::SharedPtr msg);

    void SimGimbalYawCallback(std_msgs::msg::Float64::SharedPtr msg);

    AimReference calcAimReferenceAtTime(
        double pos_t,
        double yaw_t,
        double yaw,
        double r1,
        double r2,
        double xc,
        double yc,
        double za,
        double vx,
        double vy,
        double vz,
        double dz,
        double v_yaw,
        size_t a_n,
        const std::vector<double> & dz_list,
        bool apply_pitch_gain);

    bool buildOpenSourceStyleMpcTrajectory(
        double pos_center_time,
        double yaw_center_time,
        double yaw,
        double r1,
        double r2,
        double xc,
        double yc,
        double za,
        double vx,
        double vy,
        double vz,
        double dz,
        double v_yaw,
        size_t a_n,
        const std::vector<double> & dz_list,
        std::vector<double>& yaw_ref_relative,
        std::vector<double>& pitch_ref,
        double& yaw0,
        double& yaw_start_vel,
        double& pitch_start_vel,
        AimReference& center_ref);

    //subscription
    rclcpp::Subscription<auto_aim_interfaces::msg::Target>::SharedPtr target_sub_;
    rclcpp::Subscription<auto_aim_interfaces::msg::GimbalFeed>::SharedPtr gimbal_feed_sub_;
    //publisher
    rclcpp::Publisher<auto_aim_interfaces::msg::GimbalControl>::SharedPtr control_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_array_pub_;
    rclcpp::Publisher<auto_aim_interfaces::msg::DebugController>::SharedPtr debug_pub_;

    //mujoco sim interface sub/pub
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr sim_gimbal_pitch_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr sim_gimbal_yaw_pub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr sim_fire_pub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sim_gimbal_pitch_sub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sim_gimbal_yaw_sub_;

    //弹道解算器
    std::unique_ptr<CoordSolver> coord_solver_;
    SineScanner* pitch_scanner_;

    //mpc
    std::unique_ptr<AxisTinyMPC> yaw_mpc_;
    std::unique_ptr<AxisTinyMPC> pitch_mpc_;

    bool mpc_enable_ = true;
    int mpc_horizon_ = 100;
    int mpc_half_horizon_ = 50;
    double mpc_dt_ = 0.01;

    int lock_armor_idx_ = -1;

    //param
    double shoot_speed_; //子弹飞行速度
    double shoot_delay_; //发射延迟
    double shoot_delay_spin_; //旋转延迟

    double gimbal_delay_; //云台响应延迟，单位为秒(s)
    double max_move_yaw_; //最优装甲板的最大角度，大于这个角度就不击打，单位为度

    double fire_angle_threshold_; //开火角度阈值，yaw和pitch同时小与这个值就开火

    double z_gain_; // 整车中心坐标的xyz静态补偿
    double y_gain_;
    double x_gain_;

    // pitch/yaw静态补偿
    double pitch_gain_;
    double yaw_gain_;

    double pitch_gain_factor_; //pitch动态补偿系数

    double timestamp_offset_ = 0; //时间戳偏移量
    bool is_track_;
    bool is_pitch_gain_;

    bool sentray_mode_ = false; //哨兵模式，丢失目标后云台来回扫描
    double pitch_scan_range_; //pitch扫描幅度，单位度
    double pitch_scan_f_; //pitch扫描频率，单位Hz
    double yaw_scan_speed_; //yaw旋转速度，单位度每秒
    rclcpp::Time lost_time;

    double gimbal_yaw_ = 0; //云台的yaw，pitch的偏差，用于判断是否开火
    double gimbal_pitch_ = 0; //来源与imu数据

    double send_pitch = 0;
    double send_yaw = 0;
    double send_is_fire = 0;

    double pitch_ref_ = 0;
    double yaw_ref_ = 0;

    // 前哨站模式：三块装甲板高度各不相同（相对板0 的高度差）
    bool outpost_mode_ = false;
    // ===== 2027 新装甲（点阵屏）瞄准 =====
    // 控制器按 Target.new_armor 自动启用新装甲路径（时间戳年龄补偿、未锁定时停火）。
    // new_armor_mode 仅用于实车/launch 强制；默认 false，不影响旧四板/前哨站。
    bool new_armor_mode_ = false;
    bool new_armor_ballistic_pitch_ = true; // 新装甲启用弹道下坠补偿（旧模式默认不变）
    bool new_armor_active_ = false;         // 当前回调是否为新装甲目标（决定弹道补偿）
    double new_armor_extra_delay_ = 0.0;   // 额外延迟补偿 [s]（实测标定用）
    double new_armor_max_stamp_age_ = 0.5; // 目标时间戳过旧视为无效 [s]
    // 跟随仿真器的靶标开关：只勾一个时切换模式，两个都勾/都不勾则保持原模式。
    void applyTargetMode(bool armor_on, bool outpost_on);
    bool mpc_enable_param_ = true;   // 参数里的原始值，切回四板时恢复
    bool sim_armor_enabled_ = true;
    bool sim_outpost_enabled_ = false;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sim_armor_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sim_outpost_sub_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_callback_handle_;
    static constexpr double kOutpostHeight[3] = {0.0, 0.102, 0.204};
    double outpost_max_move_yaw_ = 10.0;   // 前哨站开火窗口（板偏圆心角）[deg]
    double outpost_lock_c_yaw_ = 1e9;       // 前哨站圆心方位角（低通滤波后，1e9=未初始化）

    bool use_sim_interface_ = false;

    // 前哨站没锁定时挂起。挂起期间不瞄也不打，避免对着错误位置开火。
    bool hold_fire_ = false;

    // ===== 重装大弹丸前哨站自瞄（独立模式，默认关闭，完全不影响现有自瞄）=====
    bool outpost_heavy_mode_ = false;
    rm_auto_aim::heavy::HeavyPlannerParams heavy_base_params_;
    std::unique_ptr<rm_auto_aim::heavy::HeavyOutpostPlanner> heavy_planner_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr heavy_debug_pub_;
    bool heavy_gimbal_fb_ready_ = false;   // 是否已收到过云台角度反馈
    int heavy_debug_tick_ = 0;
    double heavy_last_cmd_yaw_ = 0.0;      // 丢锁时保持的上一次预瞄角（防止丢锁回中跳变）
    double heavy_last_cmd_pitch_ = 0.0;

    rm_auto_aim::heavy::HeavyPlannerParams loadHeavyParamsFromRos();
    void HeavyOutpostTargetCallback(const auto_aim_interfaces::msg::Target::SharedPtr & msg);
    void publishHeavyCommands(double aim_yaw_math, double aim_pitch, bool fire);
};

#endif //BUILD_GIMBAL_CONTROLLER_NODE_H
