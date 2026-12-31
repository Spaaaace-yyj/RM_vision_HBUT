// Copyright 2022 Chen Jun

#include "armor_tracker/tracker.hpp"

#include <angles/angles.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>

#include <rclcpp/logger.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// STD
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <memory>
#include <string>
#include <utility>

namespace rm_auto_aim
{
    Tracker::Tracker(double max_match_distance, double max_match_yaw_diff)
        : tracker_state(LOST),
          tracked_id(std::string("")),
          measurement(Eigen::VectorXd::Zero(4)),
          target_state(Eigen::VectorXd::Zero(11)),
          max_match_distance_(max_match_distance),
          max_match_yaw_diff_(max_match_yaw_diff)
    {
        r_params.r_azimuth = 4e-3;
        r_params.r_pitch = 4e-3;
        r_params.r_distance_base = 1.0;
        r_params.r_yaw_base = 9e-2;
        r_params.yaw_distance_log_div = 200.0;
        r_params.distance_scale = 1.0;
        r_params.yaw_scale = 1.0;
    }

    void Tracker::init(const Armors::SharedPtr& armors_msg)
    {
        if (armors_msg->armors.empty())
        {
            return;
        }

        // Simply choose the armor that is closest to image center
        double min_distance = DBL_MAX;
        tracked_armor = armors_msg->armors[0];
        for (const auto& armor : armors_msg->armors)
        {
            if (armor.distance_to_image_center < min_distance)
            {
                min_distance = armor.distance_to_image_center;
                tracked_armor = armor;
            }
        }

        tracked_id = tracked_armor.number;
        recent_numbers_.clear();
        if (new_armor_mode_ && !tracked_id.empty())
        {
            recent_numbers_.push_back(tracked_id);
        }
        updateArmorsNum(tracked_armor);
        initEKF(tracked_armor);
        RCLCPP_DEBUG(rclcpp::get_logger("armor_tracker"), "Init 11D EKF!");

        detect_count_ = 0;
        lost_count_ = 0;
        detect_elapsed_ = 0.0;
        tracker_state = DETECTING;
    }

    void Tracker::update(const Armors::SharedPtr& armors_msg)
    {
        // EKF predict
        Eigen::VectorXd ekf_prediction = ekf.predict();
        bool matched = false;
        target_state = ekf_prediction;

        if (new_armor_mode_)
        {
            // ===== 新装甲（点阵屏）：按几何匹配，不依赖 number =====
            // 1) 对每块观测选择最吻合的模型板（位置 + 朝向）；
            // 2) 位置/朝向门限内取分数最高的一块做 EKF 更新；
            // 3) number 只用于多数投票显示 tracked_id，不参与匹配。
            last_candidate_num = static_cast<int>(armors_msg->armors.size());
            last_best_pos_diff = -1.0;
            last_best_yaw_diff = -1.0;
            last_match_ok = false;

            double min_pos = DBL_MAX;
            double min_yaw = DBL_MAX;
            Armor best_armor;
            ArmorMatch best_match;
            bool have_candidate = false;

            for (const auto& armor : armors_msg->armors)
            {
                const ArmorMatch m = matchArmorNew(armor, ekf_prediction);
                if (m.id < 0) continue;
                min_pos = std::min(min_pos, m.pos_diff);
                min_yaw = std::min(min_yaw, m.yaw_diff);
                if (m.pos_diff > max_match_distance_ || m.yaw_diff > max_match_yaw_diff_) continue;
                if (!have_candidate || m.score < best_match.score)
                {
                    have_candidate = true;
                    best_match = m;
                    best_armor = armor;
                }
            }
            last_best_pos_diff = (min_pos < DBL_MAX) ? min_pos : -1.0;
            last_best_yaw_diff = (min_yaw < DBL_MAX) ? min_yaw : -1.0;

            if (have_candidate && updateOneArmor(best_armor, best_match.id))
            {
                matched = true;
                last_match_ok = true;
                tracked_armor = best_armor;
                updateArmorsNum(tracked_armor);
                updateTrackedIdVote(best_armor.number);
            }
        }
        else
        {
            int same_id_armors_count = 0;

            if (!armors_msg->armors.empty())
            {
                for (const auto& armor : armors_msg->armors)
                {
                    if (armor.number != tracked_id)
                    {
                        continue;
                    }

                    // 尽量保持目标类型一致。若某一帧大小分类抖动，可以先只按 number 匹配。
                    if (!tracked_armor.type.empty() && !armor.type.empty() && armor.type != tracked_armor.type)
                    {
                        continue;
                    }

                    same_id_armors_count++;
                    if (updateOneArmor(armor))
                    {
                        matched = true;
                        tracked_armor = armor;
                        updateArmorsNum(tracked_armor);
                    }
                }
            }

            if (!matched && same_id_armors_count == 0)
            {
                RCLCPP_WARN(rclcpp::get_logger("armor_tracker"), "No matched armor found! Same armor num = 0");
            }
        }

        clampGeometryState();
        syncCompatibilityFields();

        // Tracking state machine
        if (tracker_state == DETECTING)
        {
            if (matched)
            {
                detect_count_++;
                lost_count_ = 0;
                detect_elapsed_ += std::max(0.0, std::min(current_dt_, 0.5));
                const bool settled = !new_armor_mode_ ||
                  (detect_elapsed_ >= detect_min_time_s_);
                if (detect_count_ > tracking_thres && settled)
                {
                    detect_count_ = 0;
                    detect_elapsed_ = 0.0;
                    tracker_state = TRACKING;
                }
            }
            else if (new_armor_mode_)
            {
                // 新装甲低帧率/低召回：检测态允许短暂漏检，累计超时才判丢重初始化；
                // 漏检时清零连续匹配计数/稳定时长，要求锁定前连续稳定观测。
                detect_count_ = 0;
                detect_elapsed_ = 0.0;
                lost_count_++;
                if (lost_count_ > lost_thres)
                {
                    lost_count_ = 0;
                    tracker_state = LOST;
                }
            }
            else
            {
                detect_count_ = 0;
                tracker_state = LOST;
            }
        }
        else if (tracker_state == TRACKING)
        {
            if (!matched)
            {
                tracker_state = TEMP_LOST;
                lost_count_++;
            }
        }
        else if (tracker_state == TEMP_LOST)
        {
            if (!matched)
            {
                lost_count_++;
                if (lost_count_ > lost_thres)
                {
                    lost_count_ = 0;
                    tracker_state = LOST;
                }
            }
            else
            {
                tracker_state = TRACKING;
                lost_count_ = 0;
            }
        }
    }

    void Tracker::initEKF(const Armor& a)
    {
        const double xa = a.pose.position.x;
        const double ya = a.pose.position.y;
        const double za = a.pose.position.z;

        last_yaw_ = 0.0;
        const double raw_yaw = getRawYaw(a.pose.orientation);
        const double yaw = continuousYaw(raw_yaw, 0.0);
        last_yaw_ = yaw;

        double r = initialRadius(a);
        if (new_armor_mode_ && new_armor_fixed_radius_ > 0.0)
        {
            // 新装甲四板已知固定半径/等高：固定 r 让圆心估计更稳（l=h=0）。
            r = new_armor_fixed_radius_;
        }
        const double xc = xa + r * std::cos(yaw);
        const double yc = ya + r * std::sin(yaw);

        // state: xc, v_xc, yc, v_yc, za, v_za, yaw, v_yaw, r, l, h
        // l = r2 - r1, h = z2 - z1
        target_state = Eigen::VectorXd::Zero(11);
        target_state << xc, 0.0, yc, 0.0, za, 0.0, yaw, 0.0, r, 0.0, 0.0;

        ekf.setState(target_state, initialCovariance(a));
        syncCompatibilityFields();
    }

    void Tracker::updateArmorsNum(const Armor& armor)
    {
        if (new_armor_mode_)
        {
            // 2027 新装甲四板：同半径同高，全部按普通四板模型处理。
            tracked_armors_num = ArmorsNum::NORMAL_4;
            return;
        }
        if (armor.type == "large" && (tracked_id == "3" || tracked_id == "4" || tracked_id == "5"))
        {
            tracked_armors_num = ArmorsNum::BALANCE_2;
        }
        else if (tracked_id == "outpost")
        {
            tracked_armors_num = ArmorsNum::OUTPOST_3;
        }
        else
        {
            tracked_armors_num = ArmorsNum::NORMAL_4;
        }
    }

    bool Tracker::updateOneArmor(const Armor& a, int forced_id)
    {
        if (target_state.size() != 11)
        {
            return false;
        }

        const int id = (forced_id >= 0) ? forced_id : matchArmorId(a, target_state);
        last_model_id = id;

        const Eigen::Vector4d z = makeArmorYpdaMeasurement(a);
        const Eigen::Vector3d armor_xyz(a.pose.position.x, a.pose.position.y, a.pose.position.z);
        Eigen::Matrix4d R = makeYpdaMeasurementNoiseR(armor_xyz, z[3], r_params);
        const Eigen::MatrixXd H = hJacobian(target_state, id);

        // 调试信息：当前观测和选中的模型装甲板之间的差异
        const Eigen::Vector4d z_pred = hArmorYPDA(target_state, id);
        const Eigen::Vector3d pred_xyz = hArmorXYZ(target_state, id);
        info_position_diff = (pred_xyz - armor_xyz).norm();
        info_yaw_diff = std::abs(angles::shortest_angular_distance(z_pred[3], z[3]));
        info_lateral_diff = 0.0;
        if (new_armor_mode_)
        {
            // 把位置残差分解为沿视线径向 + 垂直于视线的横向/俯仰分量：
            // 横向误差直接决定瞄准角（也要参与板号关联），离群时整帧拒绝；
            // 径向误差（PnP 距离噪声）只影响弹道距离、对瞄准角影响小，交给下面 R 降权。
            const Eigen::Vector3d err = armor_xyz - pred_xyz;
            const Eigen::Vector3d los = armor_xyz.normalized();
            const double radial_err = err.dot(los);
            info_lateral_diff = (err - radial_err * los).norm();
            if (info_lateral_diff > robust_lateral_gate_)
            {
                return false;
            }
        }

        if (new_armor_mode_)
        {
            // 新装甲 PnP 偶发离群（侧板 yaw 分支错误、距离异常）：把对应观测分量方差放大，
            // 阻止单帧离群把圆心/朝向拖走（平滑 Huber 式降权，避免硬门限导致状态卡死：
            // 中等残差仍能缓慢纠正，只有远超门限的离群才基本忽略）。
            if (info_yaw_diff > robust_yaw_gate_)
            {
                const double ratio = info_yaw_diff / robust_yaw_gate_;
                R(3, 3) *= std::min(100.0, 4.0 * ratio * ratio);
            }
            // 位置残差大（PnP 角点/板号偶发错配）→ 方位/俯仰/距离一起强降权，
            // 避免一帧方位离群把圆心横向拖走 0.3-0.5 m（实测是偶发脱靶主因之一）。
            if (info_position_diff > robust_pos_gate_)
            {
                const double ratio = info_position_diff / robust_pos_gate_;
                const double f = std::min(1000.0, 4.0 * ratio * ratio * ratio * ratio);
                R(0, 0) *= f;
                R(1, 1) *= f;
                R(2, 2) *= f;
            }
            const double range_res = std::abs(z[2] - z_pred[2]);
            if (range_res > robust_range_gate_)
            {
                // 只降权距离分量：PnP 距离/位姿离群时不拖走圆心径向位置；
                // 方位/俯仰/朝向仍正常更新（它们决定瞄准角，且对距离离群不敏感）。
                const double ratio = range_res / robust_range_gate_;
                R(2, 2) *= std::min(100.0, 4.0 * ratio * ratio);
            }
        }

        auto h = [this, id](const Eigen::VectorXd& x) -> Eigen::VectorXd {
            return hArmorYPDA(x, id);
        };

        auto z_subtract = [](const Eigen::VectorXd& a, const Eigen::VectorXd& b) -> Eigen::VectorXd {
            Eigen::VectorXd c = a - b;
            if (c.size() >= 4)
            {
                c[0] = limitRad(c[0]);
                c[1] = limitRad(c[1]);
                c[3] = limitRad(c[3]);
            }
            return c;
        };

        measurement = z;
        R_meas_ = R;
        target_state = ekf.update(z, H, R, h, z_subtract);
        target_state(6) = limitRad(target_state(6));
        ekf.setState(target_state);

        return true;
    }

    int Tracker::matchArmorId(const Armor& a, const Eigen::VectorXd& x) const
    {
        const auto xyza_list = armorXYZAList(x);
        if (xyza_list.empty())
        {
            return 0;
        }

        std::vector<std::pair<Eigen::Vector4d, int>> xyza_i_list;
        xyza_i_list.reserve(xyza_list.size());
        for (int i = 0; i < static_cast<int>(xyza_list.size()); ++i)
        {
            xyza_i_list.push_back({xyza_list[i], i});
        }

        std::sort(
            xyza_i_list.begin(), xyza_i_list.end(),
            [](const auto& lhs, const auto& rhs) {
                const Eigen::Vector3d lhs_xyz(lhs.first(0), lhs.first(1), lhs.first(2));
                const Eigen::Vector3d rhs_xyz(rhs.first(0), rhs.first(1), rhs.first(2));

                return lhs_xyz.norm() < rhs_xyz.norm();
            });

        const Eigen::Vector3d armor_xyz(a.pose.position.x, a.pose.position.y, a.pose.position.z);
        const Eigen::Vector3d armor_ypd = xyzToYpd(armor_xyz);
        const double raw_yaw = getRawYaw(a.pose.orientation);

        int best_id = xyza_i_list.front().second;
        double min_angle_error = DBL_MAX;
        const int check_num = std::min<int>(3, xyza_i_list.size());

        for (int i = 0; i < check_num; ++i)
        {
            const auto& xyza = xyza_i_list[i].first;
            const Eigen::Vector3d pred_ypd = xyzToYpd(xyza.head<3>());

            const double armor_yaw_error = std::abs(angles::shortest_angular_distance(xyza[3], raw_yaw));
            const double view_yaw_error = std::abs(angles::shortest_angular_distance(pred_ypd[0], armor_ypd[0]));
            const double angle_error = armor_yaw_error + view_yaw_error;

            if (angle_error < min_angle_error)
            {
                min_angle_error = angle_error;
                best_id = xyza_i_list[i].second;
            }
        }

        return best_id;
    }

    Tracker::ArmorMatch Tracker::matchArmorNew(const Armor& a, const Eigen::VectorXd& x) const
    {
        ArmorMatch best;
        const auto xyza_list = armorXYZAList(x);
        if (xyza_list.empty())
        {
            return best;
        }

        const Eigen::Vector3d armor_xyz(a.pose.position.x, a.pose.position.y, a.pose.position.z);
        const Eigen::Vector3d armor_ypd = xyzToYpd(armor_xyz);
        const double raw_yaw = getRawYaw(a.pose.orientation);

        for (int i = 0; i < static_cast<int>(xyza_list.size()); ++i)
        {
            const Eigen::Vector3d pred_xyz(xyza_list[i](0), xyza_list[i](1), xyza_list[i](2));
            const Eigen::Vector3d pred_ypd = xyzToYpd(pred_xyz);
            const double pos_diff = (pred_xyz - armor_xyz).norm();
            // 板正反面对称（180° 等价于 id+2），与四块模型板逐一比较取最小即可。
            const double yaw_diff =
                std::abs(angles::shortest_angular_distance(xyza_list[i](3), raw_yaw));
            const double view_diff =
                std::abs(angles::shortest_angular_distance(pred_ypd[0], armor_ypd[0]));
            // 位置主导板号匹配（四块板间距 0.283 m，PnP 位置比 yaw 更可靠），yaw 只做轻微加权
            const double score = pos_diff + 0.05 * yaw_diff + 0.02 * view_diff;
            if (score < best.score)
            {
                best.id = i;
                best.pos_diff = pos_diff;
                best.yaw_diff = yaw_diff;
                best.view_diff = view_diff;
                best.score = score;
            }
        }
        return best;
    }

    void Tracker::updateTrackedIdVote(const std::string& number)
    {
        if (number.empty())
        {
            return;
        }
        recent_numbers_.push_back(number);
        if (recent_numbers_.size() > 9)
        {
            recent_numbers_.pop_front();
        }
        std::map<std::string, int> counts;
        for (const auto& n : recent_numbers_)
        {
            counts[n]++;
        }
        std::string best = tracked_id;
        int best_count = counts.count(tracked_id) ? counts[tracked_id] : 0;
        for (const auto& kv : counts)
        {
            if (kv.second > best_count)
            {
                best = kv.first;
                best_count = kv.second;
            }
        }
        tracked_id = best;
    }

    Eigen::Vector4d Tracker::makeArmorYpdaMeasurement(const Armor& a) const
    {
        const Eigen::Vector3d xyz(a.pose.position.x, a.pose.position.y, a.pose.position.z);
        const Eigen::Vector3d ypd = xyzToYpd(xyz);
        const double raw_yaw = getRawYaw(a.pose.orientation);

        return Eigen::Vector4d(ypd[0], ypd[1], ypd[2], raw_yaw);
    }

    Eigen::Vector3d Tracker::hArmorXYZ(const Eigen::VectorXd& x, int id) const
    {
        const int n = std::max(1, armorsNum());
        const double angle = limitRad(x[6] + id * 2.0 * M_PI / static_cast<double>(n));
        const bool use_l_h = (tracked_armors_num == ArmorsNum::NORMAL_4) && (id == 1 || id == 3);

        const double r = use_l_h ? x[8] + x[9] : x[8];
        const double armor_x = x[0] - r * std::cos(angle);
        const double armor_y = x[2] - r * std::sin(angle);
        const double armor_z = use_l_h ? x[4] + x[10] : x[4];

        return Eigen::Vector3d(armor_x, armor_y, armor_z);
    }

    Eigen::Vector4d Tracker::hArmorYPDA(const Eigen::VectorXd& x, int id) const
    {
        const int n = std::max(1, armorsNum());
        const Eigen::Vector3d xyz = hArmorXYZ(x, id);
        const Eigen::Vector3d ypd = xyzToYpd(xyz);
        const double angle = limitRad(x[6] + id * 2.0 * M_PI / static_cast<double>(n));

        return Eigen::Vector4d(ypd[0], ypd[1], ypd[2], angle);
    }

    Eigen::MatrixXd Tracker::hJacobian(const Eigen::VectorXd& x, int id) const
    {
        const int n = std::max(1, armorsNum());
        const double angle = limitRad(x[6] + id * 2.0 * M_PI / static_cast<double>(n));
        const bool use_l_h = (tracked_armors_num == ArmorsNum::NORMAL_4) && (id == 1 || id == 3);

        const double r = use_l_h ? x[8] + x[9] : x[8];
        const double dx_da = r * std::sin(angle);
        const double dy_da = -r * std::cos(angle);

        const double dx_dr = -std::cos(angle);
        const double dy_dr = -std::sin(angle);
        const double dx_dl = use_l_h ? -std::cos(angle) : 0.0;
        const double dy_dl = use_l_h ? -std::sin(angle) : 0.0;

        const double dz_dh = use_l_h ? 1.0 : 0.0;

        // ∂[armor_x, armor_y, armor_z, armor_yaw] / ∂state
        Eigen::MatrixXd H_armor_xyza(4, 11);
        // clang-format off
        H_armor_xyza <<
            1, 0, 0, 0, 0, 0, dx_da, 0, dx_dr, dx_dl,     0,
            0, 0, 1, 0, 0, 0, dy_da, 0, dy_dr, dy_dl,     0,
            0, 0, 0, 0, 1, 0,     0, 0,     0,     0, dz_dh,
            0, 0, 0, 0, 0, 0,     1, 0,     0,     0,     0;
        // clang-format on

        const Eigen::Vector3d armor_xyz = hArmorXYZ(x, id);
        const Eigen::Matrix3d H_ypd_xyz = xyzToYpdJacobian(armor_xyz);

        Eigen::MatrixXd H_armor_ypda(4, 4);
        // clang-format off
        H_armor_ypda <<
            H_ypd_xyz(0, 0), H_ypd_xyz(0, 1), H_ypd_xyz(0, 2), 0,
            H_ypd_xyz(1, 0), H_ypd_xyz(1, 1), H_ypd_xyz(1, 2), 0,
            H_ypd_xyz(2, 0), H_ypd_xyz(2, 1), H_ypd_xyz(2, 2), 0,
                         0,              0,              0, 1;
        // clang-format on

        return H_armor_ypda * H_armor_xyza;
    }

    std::vector<Eigen::Vector4d> Tracker::armorXYZAList(const Eigen::VectorXd& x) const
    {
        std::vector<Eigen::Vector4d> list;
        const int n = std::max(1, armorsNum());
        list.reserve(n);

        for (int i = 0; i < n; ++i)
        {
            const double angle = limitRad(x[6] + i * 2.0 * M_PI / static_cast<double>(n));
            const Eigen::Vector3d xyz = hArmorXYZ(x, i);
            list.emplace_back(xyz[0], xyz[1], xyz[2], angle);
        }
        return list;
    }

    void Tracker::syncCompatibilityFields()
    {
        if (target_state.size() < 11)
        {
            return;
        }
        target_state(6) = limitRad(target_state(6));
        another_r = target_state(8) + target_state(9);
        dz = target_state(10);
    }

    void Tracker::clampGeometryState()
    {
        if (target_state.size() < 11)
        {
            return;
        }

        double r1 = target_state(8);
        double r2 = target_state(8) + target_state(9);

        r1 = std::clamp(r1, 0.05, 0.50);
        r2 = std::clamp(r2, 0.05, 0.50);

        target_state(8) = r1;
        target_state(9) = r2 - r1;
        target_state(10) = std::clamp(target_state(10), -0.50, 0.50);
        target_state(6) = limitRad(target_state(6));
        if (new_armor_mode_)
        {
            // 新装甲低帧率下限制速度状态，防止一帧坏 yaw 更新把 v_yaw 打到 3-4 rad/s
            // 后外推瞄准点乱飞（实测 v_yaw 尖峰是丢锁/脱靶的主要来源）。
            target_state(1) = std::clamp(target_state(1), -3.0, 3.0);
            target_state(3) = std::clamp(target_state(3), -3.0, 3.0);
            target_state(5) = std::clamp(target_state(5), -2.0, 2.0);
            target_state(7) = std::clamp(target_state(7), -6.0, 6.0);
        }

        ekf.setState(target_state);
    }

    double Tracker::initialRadius(const Armor& armor) const
    {
        if (armor.number == "outpost")
        {
            return 0.2765;
        }
        if (armor.number == "base")
        {
            return 0.3205;
        }
        return 0.20;
    }

    Eigen::MatrixXd Tracker::initialCovariance(const Armor& armor) const
    {
        Eigen::VectorXd p0(11);
        if (new_armor_mode_)
        {
            // 新装甲：yaw 由 PnP yaw 优化给出，初值给中等不确定度；
            // r/l/h 已知（同半径同高）→ 固定，只让 EKF 估计圆心/速度/角速度。
            if (new_armor_fixed_radius_ > 0.0)
            {
                // 低速小陀螺：圆心速度/角速度初值宁可小，避免低帧率下速度随机游走
                // （v_yaw 初值方差 2.25 = std 1.5 rad/s；太大时 2-3 帧内 v_yaw 会冲到 4 rad/s，
                //  外推后瞄准点乱跳、门限拒观测，第一把锁直接坏掉）
                p0 << 1, 4, 1, 4, 1, 4, 0.25, 2.25, 1e-4, 1e-4, 1e-4;
            }
            else
            {
                p0 << 1, 4, 1, 4, 1, 4, 0.25, 2.25, 0.25, 0.05, 0.05;
            }
            return p0.asDiagonal();
        }
        const bool is_balance = armor.type == "large" &&
            (armor.number == "3" || armor.number == "4" || armor.number == "5");

        if (is_balance)
        {
            p0 << 1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1;
        }
        else if (armor.number == "outpost")
        {
            p0 << 1, 64, 1, 64, 1, 81, 0.4, 100, 1e-4, 0, 0;
        }
        else if (armor.number == "base")
        {
            p0 << 1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0;
        }
        else
        {
            p0 << 1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1;
        }

        return p0.asDiagonal();
    }

    double Tracker::orientationToYaw(const geometry_msgs::msg::Quaternion& q)
    {
        const double raw_yaw = getRawYaw(q);
        const double yaw = continuousYaw(raw_yaw, last_yaw_);
        last_yaw_ = yaw;
        return yaw;
    }

    double Tracker::getRawYaw(const geometry_msgs::msg::Quaternion& q) const
    {
        tf2::Quaternion tf_q;
        tf2::fromMsg(q, tf_q);

        double roll, pitch, yaw;
        tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);

        return yaw;
    }

    double Tracker::continuousYaw(double raw_yaw, double reference_yaw) const
    {
        return reference_yaw + angles::shortest_angular_distance(reference_yaw, raw_yaw);
    }
} // namespace rm_auto_aim

/*
                   _ooOoo_
                  o8888888o
                  88" . "88
                  (| -_- |)
                  O\  =  /O
               ____/`---'\____
             .'  \\|     |//  `.
            /  \\|||  :  |||//  \
           /  _||||| -:- |||||-  \
           |   | \\\  -  /// |   |
           | \_|  ''\---/''  |   |
           \  .-\__  `-`  ___/-. /
         ___`. .'  /--.--\  `. . __
      ."" '<  `.___\_<|>_/___.'  >'"".
     | | :  `- \`.;`\ _ /`;.`/ - ` : | |
     \  \ `-.   \_ __\ /__ _/   .-` /  /
======`-.____`-.___\_____/___.-`____.-'======
                   `=---='
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
            佛祖保佑       永无BUG
*/
