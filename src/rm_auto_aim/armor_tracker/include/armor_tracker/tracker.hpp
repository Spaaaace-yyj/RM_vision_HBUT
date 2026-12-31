// Copyright 2022 Chen Jun

#ifndef ARMOR_PROCESSOR__TRACKER_HPP_
#define ARMOR_PROCESSOR__TRACKER_HPP_

// Eigen
#include <Eigen/Eigen>

// ROS
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/vector3.hpp>

// STD
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "armor_tracker/extended_kalman_filter.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/target.hpp"

namespace rm_auto_aim
{
    struct MeasurementNoiseParams
    {
        // 对应开源 ypda 观测: [azimuth, pitch, distance, armor_yaw]
        // 注意：这里都是“方差”，不是标准差。
        double r_azimuth = 4e-3;
        double r_pitch = 4e-3;
        double r_distance_base = 1.0;
        double r_yaw_base = 9e-2;
        double yaw_distance_log_div = 200.0;

        double distance_scale = 1.0;
        double yaw_scale = 1.0;
    };

    enum class ArmorsNum { NORMAL_4 = 4, BALANCE_2 = 2, OUTPOST_3 = 3 };

    inline double limitRad(double angle)
    {
        while (angle > M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }

    inline double square(double x) { return x * x; }

    /**
     * @brief EKF坐标系下 xyz -> ypd
     * ypd = [azimuth, pitch/elevation, distance]
     */
    inline Eigen::Vector3d xyzToYpd(const Eigen::Vector3d& xyz)
    {
        const double x = xyz.x();
        const double y = xyz.y();
        const double z = xyz.z();

        const double xy_norm = std::max(std::hypot(x, y), 1e-6);
        const double distance = std::max(xyz.norm(), 1e-6);

        const double azimuth = std::atan2(y, x);
        const double pitch = std::atan2(z, xy_norm);

        return Eigen::Vector3d(azimuth, pitch, distance);
    }

    /**
     * @brief 计算 ypd = f(xyz) 的雅可比 ∂[azimuth,pitch,distance]/∂[x,y,z]
     */
    inline Eigen::Matrix3d xyzToYpdJacobian(const Eigen::Vector3d& xyz)
    {
        const double x = xyz.x();
        const double y = xyz.y();
        const double z = xyz.z();

        const double xy2 = std::max(x * x + y * y, 1e-9);
        const double xy = std::sqrt(xy2);
        const double d2 = std::max(xy2 + z * z, 1e-9);
        const double d = std::sqrt(d2);

        Eigen::Matrix3d J;
        // azimuth = atan2(y, x)
        J(0, 0) = -y / xy2;
        J(0, 1) = x / xy2;
        J(0, 2) = 0.0;

        // pitch = atan2(z, sqrt(x^2+y^2))
        J(1, 0) = -x * z / (xy * d2);
        J(1, 1) = -y * z / (xy * d2);
        J(1, 2) = xy / d2;

        // distance = sqrt(x^2+y^2+z^2)
        J(2, 0) = x / d;
        J(2, 1) = y / d;
        J(2, 2) = z / d;

        return J;
    }

    /**
     * @brief 根据开源逻辑构造 ypda 观测噪声 R。
     * measurement = [ypd_yaw, ypd_pitch, ypd_distance, armor_yaw]
     */
    inline Eigen::Matrix4d makeYpdaMeasurementNoiseR(
        const Eigen::Vector3d& armor_xyz,
        double armor_yaw,
        const MeasurementNoiseParams& params = MeasurementNoiseParams{})
    {
        Eigen::Matrix4d R = Eigen::Matrix4d::Zero();

        const Eigen::Vector3d ypd = xyzToYpd(armor_xyz);
        const double center_yaw = ypd[0];
        const double distance = ypd[2];
        const double delta_angle = limitRad(armor_yaw - center_yaw);

        R(0, 0) = params.r_azimuth;
        R(1, 1) = params.r_pitch;
        R(2, 2) = params.distance_scale * (std::log(std::abs(delta_angle) + 1.0) + params.r_distance_base);
        R(3, 3) = params.yaw_scale * (
            std::log(std::abs(distance) + 1.0) / params.yaw_distance_log_div + params.r_yaw_base);

        return R;
    }

    class Tracker
    {
    public:
        Tracker(double max_match_distance, double max_match_yaw_diff);

        using Armors = auto_aim_interfaces::msg::Armors;
        using Armor = auto_aim_interfaces::msg::Armor;

        void init(const Armors::SharedPtr& armors_msg);

        void update(const Armors::SharedPtr& armors_msg);

        // ===== 2027 新装甲板（点阵屏）跟踪支持 =====
        // 新装甲 number 可能为空/1↔3↔7 误读，不能按 number 过滤候选；
        // 打开后改为按几何（预测板位置 + 朝向）匹配，并启用位置/朝向门限。
        // 旧的旧四板/前哨站路径 (new_armor_mode_ == false) 行为完全不变。
        void setNewArmorMode(bool on) { new_armor_mode_ = on; }
        bool isNewArmorMode() const { return new_armor_mode_; }
        // 切换跟踪模式/重新初始化时清状态机，下一次检测帧重新 init。
        void reset()
        {
            tracker_state = LOST;
            detect_count_ = 0;
            lost_count_ = 0;
        }
        void setMatchParams(double max_match_distance, double max_match_yaw_diff)
        {
            max_match_distance_ = max_match_distance;
            max_match_yaw_diff_ = max_match_yaw_diff;
        }
        // 新装甲四板固定半径（默认 0.2 m，官方新装甲四板同半径同高）。
        // <=0 时退回由 EKF 估计半径（旧行为）。
        void setNewArmorFixedRadius(double radius) { new_armor_fixed_radius_ = radius; }
        // 新装甲观测噪声（方差），按仿真/实车 PnP 噪声标定。
        void setNewArmorNoise(double r_azimuth, double r_pitch, double r_distance_base,
                              double r_yaw_base)
        {
            r_params.r_azimuth = r_azimuth;
            r_params.r_pitch = r_pitch;
            r_params.r_distance_base = r_distance_base;
            r_params.r_yaw_base = r_yaw_base;
        }
        // 新装甲鲁棒更新门限：残差超过门限的观测量（PnP 距离/朝向离群）会被降权而不是拖走状态。
        // yaw 离群时忽略 yaw 分量；range 离群时忽略距离分量（保留方位/俯仰/朝向）。
        void setNewArmorRobustGates(double range_gate, double yaw_gate)
        {
            robust_range_gate_ = range_gate;
            robust_yaw_gate_ = yaw_gate;
        }
        void setNewArmorPosGate(double pos_gate) { robust_pos_gate_ = pos_gate; }
        void setNewArmorLateralGate(double lateral_gate) { robust_lateral_gate_ = lateral_gate; }
        // 进入 TRACKING 前的最短稳定观测时长 [s]：低帧率/突发帧时避免 2-3 帧就带着
        // 未收敛的 yaw/v_yaw 开火（第一把锁质量决定整局命中率）。
        void setNewArmorMinDetectTime(double t) { detect_min_time_s_ = t; }
        double current_dt_ = 0.2;  // 由节点在每次 update 前写入图像间隔

        ExtendedKalmanFilter ekf;

        int tracking_thres;
        int lost_thres;

        enum State
        {
            LOST,
            DETECTING,
            TRACKING,
            TEMP_LOST,
        } tracker_state;

        std::string tracked_id;
        Armor tracked_armor;
        ArmorsNum tracked_armors_num;

        double info_position_diff = 0.0;
        double info_yaw_diff = 0.0;
        int last_model_id = 0;

        // measurement = [ypd_yaw, ypd_pitch, ypd_distance, armor_yaw]
        Eigen::VectorXd measurement;
        Eigen::Matrix4d R_meas_;

        // state: xc, v_xc, yc, v_yc, za, v_za, yaw, v_yaw, r, l, h
        // l: r2 - r1, h: z2 - z1
        Eigen::VectorXd target_state;

        // For compatibility with old Target msg mapping
        double dz = 0.0;
        double another_r = 0.0;

        // 新装甲模式最近一次匹配诊断（供节点节流打印）
        int last_candidate_num = 0;
        double last_best_pos_diff = -1.0;
        double last_best_yaw_diff = -1.0;
        bool last_match_ok = false;

        std::vector<Eigen::Vector4d> armorXYZAList(const Eigen::VectorXd& x) const;

    private:
        void initEKF(const Armor& a);

        void updateArmorsNum(const Armor& a);

        bool updateOneArmor(const Armor& a, int forced_id = -1);

        int matchArmorId(const Armor& a, const Eigen::VectorXd& x) const;

        struct ArmorMatch
        {
            int id = -1;
            double pos_diff = 1e9;
            double yaw_diff = 1e9;
            double view_diff = 1e9;
            double score = 1e9;
        };
        ArmorMatch matchArmorNew(const Armor& a, const Eigen::VectorXd& x) const;

        void updateTrackedIdVote(const std::string& number);

        Eigen::Vector4d makeArmorYpdaMeasurement(const Armor& a) const;

        Eigen::Vector3d hArmorXYZ(const Eigen::VectorXd& x, int id) const;

        Eigen::Vector4d hArmorYPDA(const Eigen::VectorXd& x, int id) const;

        Eigen::MatrixXd hJacobian(const Eigen::VectorXd& x, int id) const;

        void syncCompatibilityFields();

        void clampGeometryState();

        double initialRadius(const Armor& armor) const;

        Eigen::MatrixXd initialCovariance(const Armor& armor) const;

        double orientationToYaw(const geometry_msgs::msg::Quaternion& q);

        double getRawYaw(const geometry_msgs::msg::Quaternion & q) const;

        double continuousYaw(double raw_yaw, double reference_yaw) const;

        int armorsNum() const { return static_cast<int>(tracked_armors_num); }

        double max_match_distance_;
        double max_match_yaw_diff_;

        int detect_count_ = 0;
        int lost_count_ = 0;
        double detect_elapsed_ = 0.0;
        double detect_min_time_s_ = 0.7;

        double last_yaw_ = 0.0;

        bool new_armor_mode_ = false;
        double new_armor_fixed_radius_ = 0.2;
        double robust_range_gate_ = 0.20;
        double robust_yaw_gate_ = 0.50;
        double robust_pos_gate_ = 0.15;
        double robust_lateral_gate_ = 0.15;
        double info_lateral_diff = 0.0;
        std::deque<std::string> recent_numbers_;

        MeasurementNoiseParams r_params;
    };

} // namespace rm_auto_aim

#endif  // ARMOR_PROCESSOR__TRACKER_HPP_
