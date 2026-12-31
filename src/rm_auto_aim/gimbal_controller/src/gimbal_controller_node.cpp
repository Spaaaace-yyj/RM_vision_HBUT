//
// Created by spaaaaace on 2026/2/17.
//

#include "../include/gimbal_controller/gimbal_controller_node.h"
#include <sstream>

GimbalControllerNode::GimbalControllerNode() : Node("GimbalControllerNode")
{
    //参数初始化
    shoot_speed_ = declare_parameter("shoot_speed", 15.0);
    shoot_delay_ = declare_parameter("shoot_delay", 0.4);
    shoot_delay_spin_ = declare_parameter("shoot_delay_spin_", 0.2);
    gimbal_delay_ = declare_parameter("gimbal_delay", 0.1);
    max_move_yaw_ = declare_parameter("max_move_yaw", 30.0);
    // 前哨站专用开火窗口：前哨站云台固定朝圆心、不追板，
    // 靠"板经过圆心方向"时开火，窗口需要单独标定。
    outpost_max_move_yaw_ = declare_parameter("outpost_max_move_yaw", 10.0);
    fire_angle_threshold_ = declare_parameter("fire_angle_threshold", 1.0);
    z_gain_ = declare_parameter("z_gain", 0.0);
    y_gain_ = declare_parameter("y_gain", 0.0);
    x_gain_ = declare_parameter("x_gain", 0.0);
    pitch_gain_ = declare_parameter("pitch_gain", 0.0);
    yaw_gain_ = declare_parameter("yaw_gain", 0.0);
    pitch_gain_factor_ = declare_parameter("pitch_gain_factor", 1.0);
    timestamp_offset_ = this->declare_parameter("timestamp_offset", 0.0);
    is_track_ = declare_parameter("is_track", true);
    is_pitch_gain_ = declare_parameter("is_pitch_gain", true);
    // 弹道解算器初始化, 定义参数
    int max_iter = declare_parameter("max_iter", 10);
    float stop_error = declare_parameter("stop_error", 0.001);
    int R_K_iter = declare_parameter("R_K_iter", 50);
    coord_solver_ = std::make_unique<CoordSolver>(max_iter, stop_error, R_K_iter);

    //mpc
    mpc_horizon_ = declare_parameter("mpc.horizon", 100);
    mpc_half_horizon_ = declare_parameter("mpc.half_horizon", 50);
    mpc_dt_ = declare_parameter("mpc.dt", 0.01);
    mpc_enable_ = declare_parameter("mpc.enable", true);
    mpc_enable_param_ = mpc_enable_;

    use_sim_interface_ = declare_parameter("use_sim_interface", false);

    // 前哨站模式：三块装甲板绕同一竖直轴旋转、高度各不相同。
    // 该模式下按板序号给每块板加固定的高度偏移（仿真实测值）。
    outpost_mode_ = declare_parameter("outpost_mode", false);
    // ===== 2027 新装甲（点阵屏）自瞄参数（默认不影响旧四板/前哨站）=====
    new_armor_mode_ = declare_parameter("new_armor_mode", false);
    new_armor_ballistic_pitch_ = declare_parameter("new_armor.ballistic_pitch", true);
    new_armor_extra_delay_ = declare_parameter("new_armor.extra_delay", 0.0);
    new_armor_max_stamp_age_ = declare_parameter("new_armor.max_stamp_age", 0.5);
    // 前哨站模式下强制关闭 MPC：MPC 追的是"装甲板轨迹"，前哨站板会转到背面，
    // 云台会被一路带跑到看不见目标的地方。四板靶标仍走 MPC。
    if (outpost_mode_)
    {
        mpc_enable_ = false;
        RCLCPP_INFO(
            this->get_logger(),
            "前哨站模式：只做三块板的高度补偿，其余逻辑与四板完全相同（已强制关闭 MPC）");
    }

    // ===== 重装机器人（42mm 大弹丸、重云台）前哨站自瞄参数（默认全部独立，outpost_heavy_mode 默认 false）=====
    outpost_heavy_mode_ = declare_parameter("outpost_heavy_mode", false);
    {
        const rm_auto_aim::heavy::HeavyPlannerParams hp;
        declare_parameter("outpost_heavy.stance_mode", hp.stance_mode);
        declare_parameter("outpost_heavy.lock_fixed_stance", hp.lock_fixed_stance);
        declare_parameter("outpost_heavy.lock_after_s", hp.lock_after_s);
        declare_parameter("outpost_heavy.yaw_filter_tau", hp.yaw_filter_tau);
        declare_parameter("outpost_heavy.yaw_offset_deg", hp.yaw_offset_deg);
        declare_parameter("outpost_heavy.fixed_dz_offset", hp.fixed_dz_offset);
        declare_parameter("outpost_heavy.pitch_trim_deg", hp.pitch_trim_deg);
        declare_parameter("outpost_heavy.plate_spacing", hp.plate_spacing);
        declare_parameter("outpost_heavy.base_z_filter_tau", hp.base_z_filter_tau);

        declare_parameter("outpost_heavy.v0", hp.ballistic.v0);
        declare_parameter("outpost_heavy.g", hp.ballistic.g);
        declare_parameter("outpost_heavy.muzzle_forward", hp.ballistic.muzzle_forward);
        declare_parameter("outpost_heavy.muzzle_up", hp.ballistic.muzzle_up);
        declare_parameter("outpost_heavy.drag_cd", hp.ballistic.drag_cd);
        declare_parameter("outpost_heavy.air_density", hp.ballistic.air_density);
        declare_parameter("outpost_heavy.projectile_mass", hp.ballistic.projectile_mass);
        declare_parameter("outpost_heavy.projectile_radius", hp.ballistic.projectile_radius);
        declare_parameter("outpost_heavy.pitch_min", hp.ballistic.pitch_min);
        declare_parameter("outpost_heavy.pitch_max", hp.ballistic.pitch_max);

        declare_parameter("outpost_heavy.w_gate", hp.w_gate);
        declare_parameter("outpost_heavy.z_gate", hp.z_gate);
        declare_parameter("outpost_heavy.max_facing_deg", hp.max_facing_deg);
        declare_parameter("outpost_heavy.yaw_settle_tol_deg", hp.yaw_settle_tol_deg);
        declare_parameter("outpost_heavy.pitch_settle_tol_deg", hp.pitch_settle_tol_deg);
        declare_parameter("outpost_heavy.settle_hold_s", hp.settle_hold_s);
        declare_parameter("outpost_heavy.pitch_step_switch_bonus_s", hp.pitch_step_switch_bonus_s);
        declare_parameter("outpost_heavy.stance_pitch_filter_tau", hp.stance_pitch_filter_tau);
        declare_parameter("outpost_heavy.shoot_delay", hp.shoot_delay);
        declare_parameter("outpost_heavy.extra_lead_s", hp.extra_lead_s);
        declare_parameter("outpost_heavy.max_stamp_age_s", hp.max_stamp_age_s);

        declare_parameter("outpost_heavy.fire_pacing_enabled", hp.fire_pacing_enabled);
        declare_parameter("outpost_heavy.shot_min_interval", hp.shot_min_interval);
        declare_parameter("outpost_heavy.pulse_duration", hp.pulse_duration);
        declare_parameter("outpost_heavy.max_shots_per_window", hp.max_shots_per_window);
        declare_parameter("outpost_heavy.window_merge_gap_s", hp.window_merge_gap_s);
        declare_parameter("outpost_heavy.heat_guard_enabled", hp.heat_guard_enabled);
        declare_parameter("outpost_heavy.heat_per_shot", hp.heat_per_shot);
        declare_parameter("outpost_heavy.heat_cool_rate", hp.heat_cool_rate);
        declare_parameter("outpost_heavy.heat_limit_safe", hp.heat_limit_safe);
    }
    if (outpost_heavy_mode_)
    {
        mpc_enable_ = false;
        RCLCPP_INFO(this->get_logger(),
                    "重装前哨站自瞄模式已启用（站桩预瞄 + 大弹丸吊射窗口开火，MPC 已关闭）");
    }

    // ===== 跟随仿真器的靶标开关（/sim/armor_enabled、/sim/outpost_enabled）=====
    sim_armor_enabled_ = !outpost_mode_;
    sim_outpost_enabled_ = outpost_mode_;
    {
        const auto sim_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
        sim_armor_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/sim/armor_enabled", sim_qos,
            [this](const std_msgs::msg::Bool::SharedPtr msg) {
                sim_armor_enabled_ = msg->data;
                applyTargetMode(sim_armor_enabled_, sim_outpost_enabled_);
            });
        sim_outpost_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/sim/outpost_enabled", sim_qos,
            [this](const std_msgs::msg::Bool::SharedPtr msg) {
                sim_outpost_enabled_ = msg->data;
                applyTargetMode(sim_armor_enabled_, sim_outpost_enabled_);
            });
    }
    param_callback_handle_ = this->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> & params) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = true;
            for (const auto & p : params) {
                if (p.get_name() == "outpost_heavy_mode") {
                    outpost_heavy_mode_ = p.as_bool();
                    if (heavy_planner_) heavy_planner_->reset();
                    if (outpost_heavy_mode_) mpc_enable_ = false;
                    RCLCPP_INFO(this->get_logger(), "云台重装前哨站模式手动切换为 %s",
                                outpost_heavy_mode_ ? "ON" : "OFF");
                    continue;
                }
                if (p.get_name() == "mpc.enable") {
                    // 前哨站模式下 MPC 被强制关闭，此时外部写入的值只记录为“切回四板后要恢复的值”
                    if (!outpost_mode_) {
                        mpc_enable_param_ = p.as_bool();
                        mpc_enable_ = mpc_enable_param_;
                    }
                    continue;
                }
                if (p.get_name() != "outpost_mode") continue;
                const bool want = p.as_bool();
                if (want == outpost_mode_) continue;
                outpost_mode_ = want;
                mpc_enable_ = want ? false : mpc_enable_param_;
                RCLCPP_INFO(this->get_logger(), "云台模式手动切换为 %s（MPC %s）",
                            want ? "OUTPOST" : "ARMOR", mpc_enable_ ? "on" : "off");
            }
            return result;
        });

    if (mpc_horizon_ < 4)
    {
        mpc_horizon_ = 100;
    }
    if (mpc_half_horizon_ <= 0 || mpc_half_horizon_ >= mpc_horizon_)
    {
        mpc_half_horizon_ = mpc_horizon_ / 2;
    }

    AxisTinyMPC::Config yaw_cfg;
    yaw_cfg.dt = mpc_dt_;
    yaw_cfg.horizon = mpc_horizon_;
    yaw_cfg.output_index = mpc_half_horizon_;
    yaw_cfg.max_acc = declare_parameter("mpc.yaw.max_acc", 200.0);
    yaw_cfg.max_vel = declare_parameter("mpc.yaw.max_vel", 50.0);
    yaw_cfg.q_pos = declare_parameter("mpc.yaw.q_pos", 1e6);
    yaw_cfg.q_vel = declare_parameter("mpc.yaw.q_vel", 0.0);
    yaw_cfg.r_acc = declare_parameter("mpc.yaw.r_acc", 1.0);
    yaw_cfg.rho = declare_parameter("mpc.yaw.rho", 1.0);
    yaw_cfg.max_iter = declare_parameter("mpc.yaw.max_iter", 50);

    AxisTinyMPC::Config pitch_cfg;
    pitch_cfg.dt = mpc_dt_;
    pitch_cfg.horizon = mpc_horizon_;
    pitch_cfg.output_index = mpc_half_horizon_;
    pitch_cfg.max_acc = declare_parameter("mpc.pitch.max_acc", 40.0);
    pitch_cfg.max_vel = declare_parameter("mpc.pitch.max_vel", 20.0);
    pitch_cfg.q_pos = declare_parameter("mpc.pitch.q_pos", 9e6);
    pitch_cfg.q_vel = declare_parameter("mpc.pitch.q_vel", 0.0);
    pitch_cfg.r_acc = declare_parameter("mpc.pitch.r_acc", 1.0);
    pitch_cfg.rho = declare_parameter("mpc.pitch.rho", 1.0);
    pitch_cfg.max_iter = declare_parameter("mpc.pitch.max_iter", 10);

    if (mpc_enable_)
    {
        yaw_mpc_ = std::make_unique<AxisTinyMPC>(yaw_cfg);
        pitch_mpc_ = std::make_unique<AxisTinyMPC>(pitch_cfg);
    }

    //哨兵扫描寻敌
    sentray_mode_ = declare_parameter("sentray_mode", false);
    pitch_scan_range_ = declare_parameter("pitch_scan_range", 20.0);
    pitch_scan_f_ = declare_parameter("pitch_scan_f", 1.0);
    yaw_scan_speed_ = declare_parameter("yaw_scan_speed", 360.0);
    pitch_scanner_ = new SineScanner(pitch_scan_range_ * (M_PI / 180.0), pitch_scan_f_);

    //subscription
    target_sub_ = this->create_subscription<auto_aim_interfaces::msg::Target>(
        "/tracker/target", rclcpp::SensorDataQoS(),
        std::bind(&GimbalControllerNode::TargetCallback, this, std::placeholders::_1));
    gimbal_feed_sub_ = this->create_subscription<auto_aim_interfaces::msg::GimbalFeed>(
        "/gimbal_feed", rclcpp::SensorDataQoS(),
        std::bind(&GimbalControllerNode::GimbalFeedCallback, this, std::placeholders::_1));
    sim_gimbal_pitch_sub_ = this->create_subscription<std_msgs::msg::Float64>(
        "/gimbal/pitch", rclcpp::SensorDataQoS(),
        std::bind(&GimbalControllerNode::SimGimbalPitchCallback, this, std::placeholders::_1));
    sim_gimbal_yaw_sub_ = this->create_subscription<std_msgs::msg::Float64>(
        "/gimbal/yaw", rclcpp::SensorDataQoS(),
        std::bind(&GimbalControllerNode::SimGimbalYawCallback, this, std::placeholders::_1));
    //publisher
    control_pub_ = this->create_publisher<auto_aim_interfaces::msg::GimbalControl>("control/gimbal_control", 10);
    marker_array_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("debug/control_visuallize", 10);
    debug_pub_ = this->create_publisher<auto_aim_interfaces::msg::DebugController>("debug/controller", 10);
    heavy_debug_pub_ = this->create_publisher<std_msgs::msg::String>("/debug/heavy_outpost", 10);
    heavy_planner_ = std::make_unique<rm_auto_aim::heavy::HeavyOutpostPlanner>(loadHeavyParamsFromRos());
    sim_gimbal_pitch_pub_ = this->create_publisher<std_msgs::msg::Float64>("/gimbal/target_pitch", 10); //mujoco sim topic
    sim_gimbal_yaw_pub_ = this->create_publisher<std_msgs::msg::Float64>("/gimbal/target_yaw", 10); //mujoco sim topic
    sim_fire_pub_ = this->create_publisher<std_msgs::msg::Bool>("/gimbal/fire", 10);
    RCLCPP_INFO(this->get_logger(), "Gimbal Controller Init!");
}

// 跟随仿真器靶标开关：只有"恰好勾选一个"时才切换模式。
// 两个都勾（场景里同时有四板和前哨站）或都不勾时保持原模式。
void GimbalControllerNode::applyTargetMode(bool armor_on, bool outpost_on)
{
    if (armor_on == outpost_on)
    {
        if (armor_on)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "ARMOR 与 OUTPOST 同时启用，云台模式保持不变（%s，MPC %s）",
                outpost_mode_ ? "OUTPOST" : "ARMOR", mpc_enable_ ? "on" : "off");
        }
        return;
    }
    const bool want_outpost = outpost_on;
    if (want_outpost == outpost_mode_) return;
    outpost_mode_ = want_outpost;
    // 前哨站模式下 MPC 会追装甲板轨迹把云台带跑，强制关闭；切回四板恢复参数值
    mpc_enable_ = want_outpost ? false : mpc_enable_param_;
    // 同步刷新参数存储，这样 ros2 param get 看到的就是真实生效的模式
    this->set_parameter(rclcpp::Parameter("outpost_mode", want_outpost));
    this->set_parameter(rclcpp::Parameter("mpc.enable", mpc_enable_));
    RCLCPP_INFO(this->get_logger(), "云台模式已切换为 %s（MPC %s，跟随仿真器靶标开关）",
                want_outpost ? "OUTPOST" : "ARMOR", mpc_enable_ ? "on" : "off");
}

static double shortestAngularDistance(double from, double to)
{
    double diff = to - from;
    while (diff > M_PI) diff -= 2.0 * M_PI;
    while (diff < -M_PI) diff += 2.0 * M_PI;
    return diff;
}

static double limitRad(double angle)
{
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

GimbalControllerNode::AimReference GimbalControllerNode::calcAimReferenceAtTime(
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
    bool apply_pitch_gain)
{
    AimReference ref;

    if (a_n == 0)
    {
        return ref;
    }

    double xc_pre = xc + vx * pos_t;
    double yc_pre = yc + vy * pos_t;
    double za_pre = za + vz * pos_t;

    double yaw_pre = yaw + v_yaw * yaw_t;

    // 找出"离圆心方向最近"的那块板（不受任何窗口限制）。
    // min_yaw 表示该板相对圆心方向的偏角，上层用它和 max_move_yaw 比较来决定是否开火。
    int min_index = 0;
    double min_yaw = 2.0 * M_PI;
    double c_yaw = std::atan2(yc_pre, xc_pre);

    for (size_t i = 0; i < a_n; ++i)
    {
        double tmp_yaw = yaw_pre + i * (2.0 * M_PI / static_cast<double>(a_n));
        tmp_yaw = std::fmod(tmp_yaw + 2.0 * M_PI, 2.0 * M_PI);

        double delta_to_0 = std::fabs(tmp_yaw - c_yaw);
        double delta_to_2pi = std::fabs(tmp_yaw - (c_yaw + 2.0 * M_PI));
        double delta_to_zero = std::min(delta_to_0, delta_to_2pi);

        if (delta_to_zero < min_yaw)
        {
            min_yaw = delta_to_zero;
            min_index = static_cast<int>(i);
        }
    }

    int best_index = min_index;

    bool use_second_pair = false;
    if (a_n == 4)
    {
        use_second_pair = (best_index % 2 == 1);
    }

    double r = use_second_pair ? r2 : r1;
    double z = za_pre + (use_second_pair ? dz : 0.0);
    if (outpost_mode_ && a_n == 3) {
      // 前哨站三块板高度不同，取被选中那块的高度偏移。偏移量由跟踪器估出来，
      // 不能写死：三块板的编号是随初始化那块板转的，写死等于把高度绑死在编号上。
      const double off = best_index < static_cast<int>(dz_list.size())
                           ? dz_list[best_index]
                           : kOutpostHeight[best_index];
      z = za_pre + off;
    }
    double armor_yaw = yaw_pre + best_index * (2.0 * M_PI / static_cast<double>(a_n));

    double x = xc_pre - r * std::cos(armor_yaw);
    double y = yc_pre - r * std::sin(armor_yaw);

    ref.yaw = -std::atan2(y, x);
    ref.pitch = std::atan2(z, std::sqrt(x * x + y * y));
    if (new_armor_active_ && new_armor_ballistic_pitch_)
    {
        // 新装甲：按弹道方程补偿下坠（云台枢轴为原点，未扣枪口前伸 0.48m）。
        // 旧四板/前哨站保持原逻辑（is_pitch_gain_ + pitch_gain_factor），不受影响。
        const auto bp = calcBallisticPitch(
            shoot_speed_, std::sqrt(x * x + y * y), z);
        if (bp.success)
        {
            ref.pitch = bp.pitch;
        }
    }
    ref.x = x;
    ref.y = y;
    ref.z = z;
    ref.armor_index = best_index;
    ref.min_yaw = min_yaw;

    if (apply_pitch_gain && is_pitch_gain_)
    {
        pitch_gain_factor_ = get_parameter("pitch_gain_factor").as_double();
        coord_solver_->bullet_speed = shoot_speed_;
        Eigen::Vector3d xyz(x, y, z);
        double send_pitch_gain = coord_solver_->dynamicCalcPitchOffset(xyz);
        send_pitch_gain = send_pitch_gain * M_PI / 180.0;
        if (pitch_gain_factor_ > 10.0)
            send_pitch_gain *= xyz.norm() * (pitch_gain_factor_ - 10.0);
        else
            send_pitch_gain *= pitch_gain_factor_;
        ref.pitch += send_pitch_gain;
        ref.pitch_gain = send_pitch_gain;
    }

    return ref;
}

bool GimbalControllerNode::buildOpenSourceStyleMpcTrajectory(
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
    AimReference& center_ref)
{
    if (a_n == 0 || mpc_horizon_ <= 1 || mpc_half_horizon_ <= 0 || mpc_half_horizon_ >= mpc_horizon_)
    {
        return false;
    }

    std::vector<double> yaw_ref_abs;
    yaw_ref_abs.reserve(mpc_horizon_);
    pitch_ref.reserve(mpc_horizon_);
    yaw_ref_relative.reserve(mpc_horizon_);

    for (int i = 0; i < mpc_horizon_; ++i)
    {
        double pos_t = pos_center_time + (static_cast<double>(i - mpc_half_horizon_) * mpc_dt_);
        double yaw_t = yaw_center_time + (static_cast<double>(i - mpc_half_horizon_) * mpc_dt_);
        auto ref = calcAimReferenceAtTime(
            pos_t, yaw_t, yaw, r1, r2, xc, yc, za, vx, vy, vz, dz, v_yaw, a_n,
            dz_list, true);

        if (i == mpc_half_horizon_)
        {
            center_ref = ref;
        }

        yaw_ref_abs.push_back(ref.yaw);
        pitch_ref.push_back(ref.pitch);
    }

    yaw0 = yaw_ref_abs[mpc_half_horizon_];
    for (int i = 0; i < mpc_horizon_; ++i)
    {
        yaw_ref_relative.push_back(shortestAngularDistance(yaw0, yaw_ref_abs[i]));
    }

    if (mpc_horizon_ >= 2)
    {
        yaw_start_vel = shortestAngularDistance(yaw_ref_relative[0], yaw_ref_relative[1]) / mpc_dt_;
        pitch_start_vel = (pitch_ref[1] - pitch_ref[0]) / mpc_dt_;
    }
    else
    {
        yaw_start_vel = 0.0;
        pitch_start_vel = 0.0;
    }

    return true;
}

void GimbalControllerNode::TargetCallback(auto_aim_interfaces::msg::Target::SharedPtr msg)
{
    // 重装大弹丸前哨站模式：完全独立的预瞄驻留 + 窗口开火链路。
    // 默认 outpost_heavy_mode=false 时下面这行不会进入，原有逻辑一行不改。
    if (outpost_heavy_mode_)
    {
        HeavyOutpostTargetCallback(msg);
        return;
    }

    static bool yaw_swap_time_init = false;
    static rclcpp::Time last_time = this->now();
    static int fps_tmp = 0;
    static int fps = 0;
    auto start_time = this->now();

    if ((start_time - last_time).seconds() < 1)
    {
        fps_tmp++;
    }
    else
    {
        fps = fps_tmp;
        RCLCPP_INFO(rclcpp::get_logger("lc_serial"), "Gimbal Serial update FPS: %d", fps);
        fps_tmp = 0;
        last_time = start_time;
    }

    if (!yaw_swap_time_init)
    {
        lost_time = this->now();
        yaw_swap_time_init = true;
    }

    auto_aim_interfaces::msg::GimbalControl control_msg;

    //保存数据
    double yaw = msg->yaw, r1 = msg->radius_1, r2 = msg->radius_2;
    double xc = msg->position.x, yc = msg->position.y, za = msg->position.z;
    double zc = za + za / 2;
    double vx = msg->velocity.x, vy = msg->velocity.y, vz = msg->velocity.z;
    double dz = msg->dz;
    double v_yaw = msg->v_yaw;
    double armor_witch = msg->type == "large" ? 0.225 : 0.135;
    size_t a_n = msg->armors_num;
    // ===== 2027 新装甲（点阵屏）：按 Target.new_armor 自动启用 =====
    // 1) 未锁定/目标过期时立即停火并保持当前瞄准（避免拿旧目标连射）；
    // 2) 用时间戳年龄补偿检测/传输延迟，瞄准弹丸到达时刻的板位置。
    const bool is_new_armor = msg->new_armor || new_armor_mode_;
    new_armor_active_ = is_new_armor;
    double target_age = 0.0;
    if (is_new_armor) {
        // 用与 now() 相同的时钟类型构造 stamp（仿真 use_sim_time 下是 ROS 时钟）
        const rclcpp::Time stamp(msg->header.stamp, this->now().get_clock_type());
        target_age = (this->now() - stamp).seconds();
        if (!msg->tracking || a_n == 0 || target_age > new_armor_max_stamp_age_) {
            send_is_fire = 0.0;
            hold_fire_ = true;
            std_msgs::msg::Bool stop_fire;
            stop_fire.data = false;
            sim_fire_pub_->publish(stop_fire);
            return;
        }
        hold_fire_ = false;
        target_age = std::clamp(target_age, 0.0, new_armor_max_stamp_age_);
    }
    // if (!msg->tracking) lock_armor_idx_ = -1;

    // 前哨站没锁定的时候不许瞄、不许开火。
    // 原来这里完全不看 tracking，跟踪器发什么位置就当目标，于是没锁定也会
    // 对着错误位置开火，云台还被带着往反方向转。四板不在这里改，保持原逻辑。
    // 判据用云台自己的 outpost_mode_，不看 msg->id。跟踪器没初始化时 id 是空的，
    // 拿 id 判断会漏掉，结果就是没锁定照样开火。
    if (outpost_mode_ && !msg->tracking) {
        send_is_fire = 0.0;
        hold_fire_ = true;                  // 控制循环里也要看这个标志
        std_msgs::msg::Bool stop_fire;
        stop_fire.data = false;
        sim_fire_pub_->publish(stop_fire);  // 仿真那边收到 false 会立刻停火
        return;
    }
    hold_fire_ = false;  // 锁定了，恢复正常瞄准和开火

    sentray_mode_ = get_parameter("sentray_mode").as_bool();
    if (a_n > 0)
    {
        z_gain_ = get_parameter("z_gain").as_double();
        y_gain_ = get_parameter("y_gain").as_double();
        x_gain_ = get_parameter("x_gain").as_double();

        //静态补偿
        za += z_gain_;

        // 弹道下坠补偿，只补高度，而且只对前哨站生效。
        // 四板有自己的一套弹道解算，这里再加一次会重复补偿，所以用 outpost_mode_ 隔开。
        // 弹丸出膛后水平匀速，竖直方向自由下落，飞行时间是水平距离除以弹速，
        // 下坠量是二分之一重力乘时间平方。四米距离、二十六米每秒大约下坠十一厘米，
        // 折成角度接近一点七度，比装甲板半宽还大，不补就打低。
        if (outpost_mode_) {
            const double horiz = std::sqrt(xc * xc + yc * yc);       // 水平距离
            const double tof = horiz / std::max(shoot_speed_, 1.0);  // 飞行时间
            za += 0.5 * 9.81 * tof * tof;                            // 抬枪补偿下坠
        }
        yc += y_gain_;
        xc += x_gain_;

        //整车中心坐标
        geometry_msgs::msg::Point point_c;
        point_c.x = xc;
        point_c.y = yc;
        point_c.z = za + dz / 2;

        // 整车速度
        geometry_msgs::msg::Point velocity_c;
        velocity_c.x = vx;
        velocity_c.y = vy;
        velocity_c.z = vz;

        // 整车角速度
        geometry_msgs::msg::Point angular_v_c;
        // 只是为了方便调试，在rviz2中显示，实际上只用到了 z 轴的角速度
        angular_v_c.x = xc;
        angular_v_c.y = yc;
        angular_v_c.z = v_yaw;

        //装甲板坐标
        bool is_current_pair = true;
        std::vector<geometry_msgs::msg::Point> points_a;
        geometry_msgs::msg::Point p_a;
        double r = 0;
        for (size_t i = 0; i < a_n; i++)
        {
            double tmp_yaw = yaw + i * (2 * M_PI / a_n);
            // Only 4 armors has 2 radius and height
            if (a_n == 4)
            {
                r = is_current_pair ? r1 : r2;
                p_a.z = za + (is_current_pair ? 0 : dz);
                is_current_pair = !is_current_pair;
            }
            else if (outpost_mode_ && a_n == 3)
            {
                // 前哨站：三块装甲板高度各不相同，偏移量用跟踪器估的，取不到再退回标称值
                r = r1;
                p_a.z = za + (i < msg->dz_list.size() ? msg->dz_list[i] : kOutpostHeight[i]);
            }
            else
            {
                r = r1;
                p_a.z = za;
            }
            p_a.x = xc - r * cos(tmp_yaw);
            p_a.y = yc - r * sin(tmp_yaw);
            points_a.push_back(p_a);
        }

        // 子弹飞行速度为, 发单延迟为 0.1s
        shoot_speed_ = get_parameter("shoot_speed").as_double();
        //todo:发射延迟是不是不应该用于补偿打击提前量的时间，而是控制开火区间，因为子弹可以看作是水流
        shoot_delay_ = get_parameter("shoot_delay").as_double();
        shoot_delay_spin_ = get_parameter("shoot_delay_spin_").as_double();

        //todo:英雄的弹道解算是不是应该考虑空气摩擦？
        //抛物线弹道解算，忽略空气摩擦
        BulletPitchResult bullet_pitch_result = calcBallisticPitch(shoot_speed_,
                                                                   std::sqrt(
                                                                       point_c.x * point_c.x + point_c.y * point_c.y) -
                                                                   r1, point_c.z);

        //求解失败退化到直线
        if (!bullet_pitch_result.success)
        {
            bullet_pitch_result.fly_time = std::sqrt(xc * xc + yc * yc) / shoot_speed_;
            RCLCPP_WARN(this->get_logger(), "bullet cal faild");
        }
        else
        {
            // RCLCPP_INFO(this->get_logger(), "bullet_pitch = %f, fly_time = %f", bullet_pitch_result.pitch, bullet_pitch_result.fly_time);
        }

        // 子弹飞行时间加上发单延迟和云台延迟
        double delay_translation = shoot_delay_ + bullet_pitch_result.fly_time;

        // 整车预测坐标
        geometry_msgs::msg::Point point_c_pre;
        point_c_pre.x = point_c.x + velocity_c.x * delay_translation;
        point_c_pre.y = point_c.y + velocity_c.y * delay_translation;
        point_c_pre.z = point_c.z + velocity_c.z * delay_translation;

        // 整车角度预测，子弹飞行时间加上发单延迟
        double delay_spin = shoot_delay_spin_ + bullet_pitch_result.fly_time;
        if (is_new_armor) {
            // tracker 已把状态外推到 header.stamp；这里补上消息年龄 + 弹道飞行时间，
            // 瞄的是"弹丸到达时刻"的装甲板位置。
            delay_translation += target_age + new_armor_extra_delay_;
            delay_spin += target_age + new_armor_extra_delay_;
        }
        double yaw_pre = yaw + angular_v_c.z * delay_spin;

        //装甲板坐标预测
        is_current_pair = true;
        std::vector<geometry_msgs::msg::Point> points_a_pre;
        r = 0;
        for (size_t i = 0; i < a_n; i++)
        {
            double tmp_yaw = yaw_pre + i * (2 * M_PI / a_n);
            // Only 4 armors has 2 radius and height
            if (a_n == 4)
            {
                r = is_current_pair ? r1 : r2;
                p_a.z = za + (is_current_pair ? 0 : dz);
                is_current_pair = !is_current_pair;
            }
            else if (outpost_mode_ && a_n == 3)
            {
                // 前哨站：三块装甲板高度各不相同，偏移量用跟踪器估的，取不到再退回标称值
                r = r1;
                p_a.z = za + (i < msg->dz_list.size() ? msg->dz_list[i] : kOutpostHeight[i]);
            }
            else
            {
                r = r1;
                p_a.z = za;
            }
            p_a.x = point_c_pre.x - r * cos(tmp_yaw);
            p_a.y = point_c_pre.y - r * sin(tmp_yaw);
            points_a_pre.push_back(p_a);
        }

        // 匹配最优装甲板
        // 按照v_yaw，优先选择最接近面朝摄像头的装甲板，面朝摄像头的装甲板的yaw为0
        // 如果最接近0的yaw大于另一个阈值，则认为没有最优装甲板，不进行射击
        double target_yaw = yaw;
        if (is_track_)
        {
            // 由于云台转动的延迟，进行最优装甲板筛选时，多预测一点，这里的delay应该比上面的delay大
            target_yaw += angular_v_c.z * (delay_spin + gimbal_delay_);
        }

        int index = 0;
        double min_yaw = 2 * M_PI;
        double c_yaw = atan2(point_c.y, point_c.x);

        for (size_t i = 0; i < a_n; i++)
        {
            double tmp_yaw = target_yaw + i * (2 * M_PI / a_n);
            //限制范围
            tmp_yaw = std::fmod(tmp_yaw + 2 * M_PI, 2 * M_PI);
            double delta_to_0 = std::fabs(tmp_yaw - c_yaw);
            double delta_to_2pi = std::fabs(tmp_yaw - (c_yaw + 2 * M_PI));
            double delta_to_zero = std::min(delta_to_0, delta_to_2pi);

            if (delta_to_zero < min_yaw)
            {
                min_yaw = delta_to_zero;
                index = i;
            }
        }

        // double enter_angle = 40.0 * M_PI / 180.0;
        // double leave_angle = 70.0 * M_PI / 180.0;
        // if (lock_armor_idx_ == -1)
        // {
        //     // 未锁定
        //     if (min_yaw < enter_angle)
        //     {
        //         lock_armor_idx_ = index;
        //     }
        // }
        // else
        // {
        //     // 已锁定
        //     double lock_yaw = target_yaw + lock_armor_idx_ * (2 * M_PI / a_n);
        //
        //     double delta_to_0 = fabs(lock_yaw - c_yaw);
        //     double delta_to_2pi = fabs(lock_yaw - (c_yaw + 2 * M_PI));
        //     double lock_delta = std::min(delta_to_0, delta_to_2pi);
        //
        //     if (lock_delta > leave_angle)
        //     {
        //         lock_armor_idx_ = -1;
        //     }
        // }
        //
        // if (lock_armor_idx_ != -1)
        //     index = lock_armor_idx_;

        //击打装甲板的世界坐标
        double x, y, z;

        // 最高那块板单独多抬一点。这是测试用的经验补偿，不是弹道解算。
        // 它比相机高，云台瞄它时实际俯仰比指令低，弹着点一直在板下方。
        // 只在选中的是最高那块时才抬，中下两块完全不受影响。
        // 正确做法是按弹速、飞行时间、重力下坠算出需要的抬枪角，而不是加固定偏移。
        if (outpost_mode_ && a_n == 3 && index == static_cast<int>(a_n) - 1) {
            const double lift = std::max(0.0, get_parameter_or("outpost_top_lift", 0.10));
            points_a[index].z += lift;
            points_a_pre[index].z += lift;
            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_clock(), 2000, "打最高那块板，俯仰补 %.2f 米", lift);
        }

        if (is_track_)
        {
            x = points_a_pre[index].x;
            y = points_a_pre[index].y;
            z = points_a_pre[index].z;
        }
        else
        {
            x = points_a[index].x;
            y = points_a[index].y;
            z = points_a[index].z;
        }

        auto_aim_interfaces::msg::DebugController debug_msg;
        // 计算需要击打的装甲板的云台姿态
        //pitch不用预测的点，速度噪声会导致预测点的高度出现跳跃
        BulletPitchResult bullet_pitch_send = calcBallisticPitch(shoot_speed_,
                                                                 std::sqrt(
                                                                     points_a[index].x * points_a[index].x + points_a[
                                                                         index].y * points_a[index].y),
                                                                 points_a[index].z);
        // 新装甲路径总是启用弹道下坠补偿（旧四板默认 is_pitch_gain=false 保持原行为）：
        // 无补偿时 2.8m 偏移约 4cm 仍在板内，3.8m 下坠超过板半高会全脱靶（实测 0/46）。
        // 注意 calcBallisticPitch 以云台枢轴为原点（未扣枪口前伸 0.48m），远距略偏保守但落在板内。
        if (bullet_pitch_send.success && (is_pitch_gain_ || (is_new_armor && new_armor_ballistic_pitch_)))
        {
            send_pitch = bullet_pitch_send.pitch;
        }
        else
        {
            send_pitch = atan2(points_a[index].z,
                               sqrt(points_a[index].x * points_a[index].x + points_a[index].y * points_a[index].y));
        }
        send_yaw = -atan2(y, x);
        send_is_fire = 0;
        pitch_ref_ = send_pitch;
        yaw_ref_ = send_yaw;

        bool mpc_used = false;
        AimReference center_ref;
        std::vector<double> yaw_ref_relative;
        std::vector<double> pitch_ref;
        double yaw0 = send_yaw;
        double yaw_start_vel = 0.0;
        double pitch_start_vel = 0.0;

        double mpc_yaw_center_time = is_track_ ? delay_spin : 0.0;
        double mpc_pos_center_time = is_track_ ? delay_translation : 0.0;
        bool trajectory_ready = buildOpenSourceStyleMpcTrajectory(
            mpc_pos_center_time,
            mpc_yaw_center_time,
            yaw,
            r1,
            r2,
            point_c_pre.x,
            point_c_pre.y,
            point_c_pre.z,
            vx,
            vy,
            vz,
            dz,
            v_yaw,
            a_n,
            msg->dz_list,
            yaw_ref_relative,
            pitch_ref,
            yaw0,
            yaw_start_vel,
            pitch_start_vel,
            center_ref);

        if (trajectory_ready)
        {
            x = center_ref.x;
            y = center_ref.y;
            z = center_ref.z;
            index = center_ref.armor_index;
            min_yaw = center_ref.min_yaw;
            send_yaw = center_ref.yaw;
            send_pitch = center_ref.pitch;
            // 关键：yaw_ref_ 必须跟着更新，否则开火判断用的还是上面"追板"的
            // 角度，而云台实际朝的是 center_ref（前哨站模式=圆心方向），
            // 两者之差会一直等于"板偏圆心角"，导致云台偏好几度就开火、全部横偏。
            yaw_ref_ = send_yaw;
            pitch_ref_ = send_pitch;
        }

        if (trajectory_ready &&
            static_cast<int>(yaw_ref_relative.size()) > mpc_half_horizon_ &&
            static_cast<int>(pitch_ref.size()) > mpc_half_horizon_)
        {
            debug_msg.yaw_ref = limitRad(yaw_ref_relative[mpc_half_horizon_] + yaw0);
            debug_msg.pitch_ref = pitch_ref[mpc_half_horizon_];
        }
        else
        {
            debug_msg.yaw_ref = send_yaw;
            debug_msg.pitch_ref = send_pitch;
        }

        if (mpc_enable_ && yaw_mpc_ && pitch_mpc_ && trajectory_ready &&
            static_cast<int>(yaw_ref_relative.size()) >= mpc_horizon_ &&
            static_cast<int>(pitch_ref.size()) >= mpc_horizon_)
        {
            auto clampFinite = [](double v, double limit)
            {
                if (!std::isfinite(v))
                {
                    return 0.0;
                }
                return std::clamp(v, -limit, limit);
            };

            double safe_yaw_start_vel = clampFinite(yaw_start_vel, 6.0);
            double safe_pitch_start_vel = clampFinite(pitch_start_vel, 4.0);
            auto yaw_cmd = yaw_mpc_->solve(yaw_ref_relative[0], safe_yaw_start_vel, yaw_ref_relative);
            auto pitch_cmd = pitch_mpc_->solve(pitch_ref[0], pitch_start_vel, pitch_ref);

            if (yaw_cmd.success)
            {
                send_yaw = limitRad(yaw_cmd.pos + yaw0);
                mpc_used = true;
                debug_msg.yaw_vel = yaw_cmd.vel;
                debug_msg.yaw_acc = yaw_cmd.acc;
                control_msg.yaw_vel_speed = static_cast<float>(yaw_cmd.vel);
                control_msg.yaw_acc = static_cast<float>(yaw_cmd.acc);
                RCLCPP_DEBUG(
                    this->get_logger(),
                    "[MPC yaw] yaw_pos = %f, yaw_vel = %f, yaw_acc = %f",
                    yaw_cmd.pos, yaw_cmd.vel, yaw_cmd.acc);
            }

            else
            {
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(),
                    *this->get_clock(),
                    500,
                    "[MPC SOLVE FAILED] yaw_success=%d pitch_success=%d yaw0=%.4f yaw_start_vel=%.4f pitch0=%.4f pitch_start_vel=%.4f yaw_ref0=%.4f yaw_ref_mid=%.4f yaw_ref_last=%.4f",
                    yaw_cmd.success,
                    pitch_cmd.success,
                    yaw0,
                    yaw_start_vel,
                    pitch_ref.empty() ? 0.0 : pitch_ref[0],
                    pitch_start_vel,
                    yaw_ref_relative.empty() ? 0.0 : yaw_ref_relative[0],
                    yaw_ref_relative.size() > static_cast<size_t>(mpc_half_horizon_) ? yaw_ref_relative[
                        mpc_half_horizon_] : 0.0,
                    yaw_ref_relative.empty() ? 0.0 : yaw_ref_relative.back());
            }
        }
        else
        {
            // 新装甲路径默认关闭 MPC（固定频率外推 + 弹道解算），不要每 0.5 s 刷 WARN
            if (is_new_armor) {
                RCLCPP_DEBUG_THROTTLE(
                    this->get_logger(),
                    *this->get_clock(),
                    5000,
                    "[MPC SKIP] enable=%d trajectory_ready=%d",
                    mpc_enable_,
                    trajectory_ready);
            } else {
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(),
                    *this->get_clock(),
                    500,
                    "[MPC SKIP] enable=%d yaw_mpc=%d pitch_mpc=%d trajectory_ready=%d yaw_size=%ld pitch_size=%ld horizon=%d",
                    mpc_enable_,
                    static_cast<bool>(yaw_mpc_),
                    static_cast<bool>(pitch_mpc_),
                    trajectory_ready,
                    yaw_ref_relative.size(),
                    pitch_ref.size(),
                    mpc_horizon_);
            }
        }

        debug_msg.pitch_send = send_pitch;
        debug_msg.yaw_send = send_yaw;
        debug_msg.armor_x = x;
        debug_msg.armor_y = y;
        debug_msg.armor_z = z;

        // 对抬枪角度进行增益
        // if (is_pitch_gain_)
        // {
        //     pitch_gain_factor_ = get_parameter("pitch_gain_factor").as_double();
        //     coord_solver_->bullet_speed = shoot_speed_;
        //     Eigen::Vector3d xyz(x, y, z);
        //     double send_pitch_gain = coord_solver_->dynamicCalcPitchOffset(xyz);
        //     send_pitch_gain = send_pitch_gain * M_PI / 180.0;
        //     debug_msg.send_pitch_gain = send_pitch_gain;
        //     if (pitch_gain_factor_ > 10.0)
        //         send_pitch_gain *= xyz.norm() * (pitch_gain_factor_ - 10.0);
        //     else
        //         send_pitch_gain *= pitch_gain_factor_;
        //     send_pitch += send_pitch_gain;
        // }


        //开火控制
        Eigen::Vector3d xyz(x, y, z);
        //装甲板尺寸内
        double shoot_diff = atan((armor_witch / 2) / xyz.norm());
        debug_msg.target_yaw2real_error = std::fabs(yaw_ref_ - gimbal_yaw_);
        static int loss_cnt = 0;
        //如果云台yaw、pitch与当前目标yaw、pitch的差值小于阈值，则认为云台已经对准目标，可以进行射击
        if (std::fabs(yaw_ref_ - gimbal_yaw_) < fire_angle_threshold_ * shoot_diff
            // std::fabs(pitch_ref_ - gimbal_pitch_) < fire_angle_threshold_ * shoot_diff
        )
        {
            send_is_fire = 1.0;
            loss_cnt = 0;
        }
        else
        {
            loss_cnt++;
            if (loss_cnt > 0)
                send_is_fire = 0.0;
            else
                send_is_fire = 1.0;
        }
        debug_pub_->publish(debug_msg);
        //todo:写死
        // RCLCPP_INFO(this->get_logger(), "yaw_deff = %f", std::fabs(yaw_ref_ - gimbal_yaw_));

        //开火窗口范围，max_move_yaw_单位度，只有在窗口内的装甲板才开火
        //TODO：是不是可以当超出窗口的时候直接去追下一个装甲板，而不是只不开火
        max_move_yaw_ = get_parameter("max_move_yaw").as_double();

        if (min_yaw > max_move_yaw_ * M_PI / 180)
        {
            // RCLCPP_WARN(rclcpp::get_logger("lc_serial"), "No optimal armor, now min yaw: %f", min_yaw * 180 / M_PI);
            send_is_fire = 0.0;
        }
        control_msg.is_fire = send_is_fire;
        control_msg.yaw = send_yaw;
        control_msg.pitch = send_pitch;
        control_msg.tracing = 1.0;

        std_msgs::msg::Float64 sim_pitch_msg, sim_yaw_msg;
        std_msgs::msg::Bool sim_fire_msg;
        // 前哨站挂起时强制停火，角度也不再下发，云台就停在原地不乱转
        sim_fire_msg.data = (!hold_fire_ && control_msg.is_fire > 0);
        sim_yaw_msg.data = -send_yaw;
        sim_pitch_msg.data = send_pitch;

        // 瞄准角一直下发，未锁定时也不停。之前连角度一起拦了，结果跟踪一断云台
        // 就冻在原地不动，看起来像是不跟瞄。这里只拦开火，瞄准照常。
        sim_gimbal_pitch_pub_->publish(sim_pitch_msg);
        sim_gimbal_yaw_pub_->publish(sim_yaw_msg);
        sim_fire_pub_->publish(sim_fire_msg);

        //===================DEBUG=======================
        visualization_msgs::msg::MarkerArray markers;

        visualization_msgs::msg::Marker shoot_point_marker;
        shoot_point_marker.header.frame_id = "odom";
        shoot_point_marker.header.stamp = msg->header.stamp;
        shoot_point_marker.ns = "shoot_point";
        shoot_point_marker.id = 0;
        shoot_point_marker.type = visualization_msgs::msg::Marker::SPHERE;
        shoot_point_marker.action = visualization_msgs::msg::Marker::ADD;
        shoot_point_marker.pose.position.x = x;
        shoot_point_marker.pose.position.y = y;
        shoot_point_marker.pose.position.z = z;
        shoot_point_marker.scale.x = 0.1;
        shoot_point_marker.scale.y = 0.1;
        shoot_point_marker.scale.z = 0.1;
        shoot_point_marker.color.r = 0.0;
        shoot_point_marker.color.g = 0.1;
        shoot_point_marker.color.b = 0.5;
        shoot_point_marker.color.a = 0.4;
        markers.markers.push_back(shoot_point_marker);

        visualization_msgs::msg::Marker target_armor_marker;
        target_armor_marker.header.frame_id = "odom";
        target_armor_marker.header.stamp = msg->header.stamp;
        target_armor_marker.ns = "target_point";
        target_armor_marker.id = 0;
        target_armor_marker.type = visualization_msgs::msg::Marker::SPHERE;
        target_armor_marker.action = visualization_msgs::msg::Marker::ADD;
        target_armor_marker.pose.position.x = points_a[index].x;
        target_armor_marker.pose.position.y = points_a[index].y;
        target_armor_marker.pose.position.z = points_a[index].z;
        target_armor_marker.scale.x = 0.05;
        target_armor_marker.scale.y = 0.05;
        target_armor_marker.scale.z = 0.05;
        target_armor_marker.color.r = 1.0;
        target_armor_marker.color.g = 0.6;
        target_armor_marker.color.b = 0.0;
        target_armor_marker.color.a = 0.9;
        markers.markers.push_back(target_armor_marker);

        visualization_msgs::msg::Marker yaw_marker;
        yaw_marker.header.frame_id = "odom";
        yaw_marker.header.stamp = msg->header.stamp;
        yaw_marker.ns = "bullet_path";
        yaw_marker.id = 0;
        yaw_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        yaw_marker.action = visualization_msgs::msg::Marker::ADD;
        yaw_marker.scale.x = 0.01;
        yaw_marker.scale.y = 0.01;
        yaw_marker.scale.z = 0.01;
        yaw_marker.color.r = 1.0;
        yaw_marker.color.g = 0.5;
        yaw_marker.color.b = 0.5;
        yaw_marker.color.a = 0.9;
        geometry_msgs::msg::Point p0;
        p0.x = 0;
        p0.y = 0;
        p0.z = 0;
        geometry_msgs::msg::Point pa;
        pa.x = points_a[index].x;
        pa.y = points_a[index].y;
        pa.z = points_a[index].z;
        yaw_marker.points.push_back(p0);
        yaw_marker.points.push_back(point_c);
        yaw_marker.points.push_back(pa);
        markers.markers.push_back(yaw_marker);

        yaw_marker.id = 2;
        yaw_marker.color.r = 0.0;
        yaw_marker.color.g = 1.0;
        yaw_marker.color.b = 0.5;
        yaw_marker.color.a = 0.9;
        yaw_marker.points.clear();
        yaw_marker.points.push_back(point_c);
        pa.x = x;
        pa.y = y;
        pa.z = z;
        yaw_marker.points.push_back(pa);
        markers.markers.push_back(yaw_marker);
        marker_array_pub_->publish(markers);
        lost_time = this->now();
    }
    else
    {
        double dt = (lost_time - this->now()).seconds();
        control_msg.tracing = 0.0;
        // 目标丢失时必须显式停火：仿真侧 fire_command_timeout=0 会保持上一条 true 一直连射。
        std_msgs::msg::Bool sim_fire_msg;
        sim_fire_msg.data = false;
        sim_fire_pub_->publish(sim_fire_msg);
        if (sentray_mode_)
        {
            control_msg.is_fire = 0;
            control_msg.pitch = pitch_scanner_->getValue() + (-5.0 * (M_PI / 180.0));
            control_msg.yaw = send_yaw + yaw_scan_speed_ * (M_PI / 180.0) * dt;
            //TODO:这个IMU角度范围是360还是正负180？
            while (control_msg.yaw - gimbal_yaw_ > M_PI)
                control_msg.yaw -= 2.0 * M_PI;

            while (control_msg.yaw - gimbal_yaw_ < -M_PI)
                control_msg.yaw += 2.0 * M_PI;
        }
    }
    control_pub_->publish(control_msg);
}

void GimbalControllerNode::SimGimbalPitchCallback(std_msgs::msg::Float64::SharedPtr msg)
{
    gimbal_pitch_ = msg->data;
    heavy_gimbal_fb_ready_ = true;
}

void GimbalControllerNode::SimGimbalYawCallback(std_msgs::msg::Float64::SharedPtr msg)
{
    gimbal_yaw_ = -msg->data;
    heavy_gimbal_fb_ready_ = true;
}

void GimbalControllerNode::GimbalFeedCallback(auto_aim_interfaces::msg::GimbalFeed::SharedPtr msg)
{
    gimbal_yaw_ = msg->yaw;
    gimbal_pitch_ = msg->pitch;
    heavy_gimbal_fb_ready_ = true;
}

// ==================== 重装前哨站自瞄独立实现 ====================

rm_auto_aim::heavy::HeavyPlannerParams GimbalControllerNode::loadHeavyParamsFromRos()
{
    using namespace rm_auto_aim::heavy;
    HeavyPlannerParams p = heavy_base_params_;
    auto gd = [this](const std::string & n, double d) {
        return this->get_parameter_or<double>(n, d);
    };
    auto gb = [this](const std::string & n, bool d) {
        return this->get_parameter_or<bool>(n, d);
    };
    p.stance_mode = get_parameter_or<std::string>("outpost_heavy.stance_mode", p.stance_mode);
    p.lock_fixed_stance = gb("outpost_heavy.lock_fixed_stance", p.lock_fixed_stance);
    p.lock_after_s = gd("outpost_heavy.lock_after_s", p.lock_after_s);
    p.yaw_filter_tau = gd("outpost_heavy.yaw_filter_tau", p.yaw_filter_tau);
    p.yaw_offset_deg = gd("outpost_heavy.yaw_offset_deg", p.yaw_offset_deg);
    p.fixed_dz_offset = gd("outpost_heavy.fixed_dz_offset", p.fixed_dz_offset);
    p.pitch_trim_deg = gd("outpost_heavy.pitch_trim_deg", p.pitch_trim_deg);
    p.plate_spacing = gd("outpost_heavy.plate_spacing", p.plate_spacing);
    p.base_z_filter_tau = gd("outpost_heavy.base_z_filter_tau", p.base_z_filter_tau);

    p.ballistic.v0 = gd("outpost_heavy.v0", p.ballistic.v0);
    p.ballistic.g = gd("outpost_heavy.g", p.ballistic.g);
    p.ballistic.muzzle_forward = gd("outpost_heavy.muzzle_forward", p.ballistic.muzzle_forward);
    p.ballistic.muzzle_up = gd("outpost_heavy.muzzle_up", p.ballistic.muzzle_up);
    p.ballistic.drag_cd = gd("outpost_heavy.drag_cd", p.ballistic.drag_cd);
    p.ballistic.air_density = gd("outpost_heavy.air_density", p.ballistic.air_density);
    p.ballistic.projectile_mass = gd("outpost_heavy.projectile_mass", p.ballistic.projectile_mass);
    p.ballistic.projectile_radius = gd("outpost_heavy.projectile_radius", p.ballistic.projectile_radius);
    p.ballistic.pitch_min = gd("outpost_heavy.pitch_min", p.ballistic.pitch_min);
    p.ballistic.pitch_max = gd("outpost_heavy.pitch_max", p.ballistic.pitch_max);

    p.w_gate = gd("outpost_heavy.w_gate", p.w_gate);
    p.z_gate = gd("outpost_heavy.z_gate", p.z_gate);
    p.max_facing_deg = gd("outpost_heavy.max_facing_deg", p.max_facing_deg);
    p.yaw_settle_tol_deg = gd("outpost_heavy.yaw_settle_tol_deg", p.yaw_settle_tol_deg);
    p.pitch_settle_tol_deg = gd("outpost_heavy.pitch_settle_tol_deg", p.pitch_settle_tol_deg);
    p.settle_hold_s = gd("outpost_heavy.settle_hold_s", p.settle_hold_s);
    p.pitch_step_switch_bonus_s = gd("outpost_heavy.pitch_step_switch_bonus_s", p.pitch_step_switch_bonus_s);
    p.stance_pitch_filter_tau = gd("outpost_heavy.stance_pitch_filter_tau", p.stance_pitch_filter_tau);
    p.shoot_delay = gd("outpost_heavy.shoot_delay", p.shoot_delay);
    p.extra_lead_s = gd("outpost_heavy.extra_lead_s", p.extra_lead_s);
    p.max_stamp_age_s = gd("outpost_heavy.max_stamp_age_s", p.max_stamp_age_s);

    p.fire_pacing_enabled = gb("outpost_heavy.fire_pacing_enabled", p.fire_pacing_enabled);
    p.shot_min_interval = gd("outpost_heavy.shot_min_interval", p.shot_min_interval);
    p.pulse_duration = gd("outpost_heavy.pulse_duration", p.pulse_duration);
    p.max_shots_per_window = static_cast<int>(
        get_parameter_or<int64_t>("outpost_heavy.max_shots_per_window", p.max_shots_per_window));
    p.window_merge_gap_s = gd("outpost_heavy.window_merge_gap_s", p.window_merge_gap_s);
    p.heat_guard_enabled = gb("outpost_heavy.heat_guard_enabled", p.heat_guard_enabled);
    p.heat_per_shot = gd("outpost_heavy.heat_per_shot", p.heat_per_shot);
    p.heat_cool_rate = gd("outpost_heavy.heat_cool_rate", p.heat_cool_rate);
    p.heat_limit_safe = gd("outpost_heavy.heat_limit_safe", p.heat_limit_safe);
    return p;
}

void GimbalControllerNode::publishHeavyCommands(double aim_yaw_math, double aim_pitch, bool fire)
{
    // 仿真接口：/gimbal/target_yaw 收标准数学 yaw（绕 +Z CCW 为正），pitch 抬头为正
    std_msgs::msg::Float64 sim_yaw_msg, sim_pitch_msg;
    std_msgs::msg::Bool sim_fire_msg;
    sim_yaw_msg.data = aim_yaw_math;
    sim_pitch_msg.data = aim_pitch;
    sim_fire_msg.data = fire;
    sim_gimbal_yaw_pub_->publish(sim_yaw_msg);
    sim_gimbal_pitch_pub_->publish(sim_pitch_msg);
    sim_fire_pub_->publish(sim_fire_msg);

    // 真车串口接口（lc_serial）：与现有 send_yaw 约定一致（control_msg.yaw = -数学yaw，
    // serial_node 默认 reverse_send_yaw=true 再取反一次发给下位机）。
    // 站桩模式下速度/加速度前馈全部给 0，不干扰重云台稳态保持。
    auto_aim_interfaces::msg::GimbalControl control_msg;
    control_msg.yaw = static_cast<float>(-aim_yaw_math);
    control_msg.pitch = static_cast<float>(aim_pitch);
    control_msg.is_fire = fire ? 1.0f : 0.0f;
    control_msg.tracing = 1.0f;
    control_msg.yaw_vel_speed = 0.0f;
    control_msg.yaw_acc = 0.0f;
    control_pub_->publish(control_msg);
}

void GimbalControllerNode::HeavyOutpostTargetCallback(const auto_aim_interfaces::msg::Target::SharedPtr & msg)
{
    using namespace rm_auto_aim::heavy;
    const rclcpp::Time now = this->now();
    const double now_s = now.seconds();

    // 每次回调刷新参数，支持 ros2 param set 在线调参（只影响本独立模式）
    heavy_planner_->setParams(loadHeavyParamsFromRos());

    OutpostModelInput m;
    m.valid = (msg->armors_num == 3);
    m.spin_locked = msg->tracking;  // tracker 在方向锁定后才置 tracking=true
    m.xc = msg->position.x;
    m.yc = msg->position.y;
    m.za = msg->position.z;
    m.phase_yaw = msg->yaw;
    m.v_yaw = msg->v_yaw;
    m.radius = msg->radius_1 > 0.05 ? msg->radius_1 : 0.2765;
    m.dz[0] = msg->dz_list.size() > 0 ? msg->dz_list[0] : 0.0;
    m.dz[1] = msg->dz_list.size() > 1 ? msg->dz_list[1] : 0.102;
    m.dz[2] = msg->dz_list.size() > 2 ? msg->dz_list[2] : 0.204;
    m.stamp = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;

    // 云台真实角度（数学 yaw = -gimbal_yaw_，pitch 直接用 gimbal_pitch_）
    const double actual_yaw_math = -gimbal_yaw_;
    const double actual_pitch = gimbal_pitch_;

    const auto out = heavy_planner_->update(
        now_s, m, heavy_gimbal_fb_ready_, actual_yaw_math, actual_pitch);

    // 丢锁或模型无效时：保持上一次预瞄角（从未预瞄过时保持 0 朝向正前方），并且强制停火。
    // 绝不在丢锁瞬间把云台拉回 (0,0) 引起乱动或丢失相机视野。
    double cmd_yaw = out.stance_yaw;
    double cmd_pitch = out.stance_pitch;
    if (out.stance_valid) {
        heavy_last_cmd_yaw_ = cmd_yaw;
        heavy_last_cmd_pitch_ = cmd_pitch;
    } else {
        cmd_yaw = heavy_last_cmd_yaw_;
        cmd_pitch = heavy_last_cmd_pitch_;
    }
    const bool fire = out.fire && out.stance_valid;
    publishHeavyCommands(cmd_yaw, cmd_pitch, fire);

    // 兼容已有 debug/controller 话题
    auto_aim_interfaces::msg::DebugController debug_msg;
    debug_msg.yaw_send = cmd_yaw;
    debug_msg.pitch_send = cmd_pitch;
    debug_msg.yaw_ref = cmd_yaw;
    debug_msg.pitch_ref = cmd_pitch;
    debug_msg.target_yaw2real_error =
        std::abs(rm_auto_aim::heavy::shortestAngularDistance(actual_yaw_math, cmd_yaw));
    debug_msg.armor_x = m.xc;
    debug_msg.armor_y = m.yc;
    debug_msg.armor_z = m.za;
    debug_pub_->publish(debug_msg);

    // 结构化 JSON 调试话题，供自动测试与离线复盘采集窗口/热量/偏差数据
    if (++heavy_debug_tick_ % 5 == 0 && heavy_debug_pub_) {
        std::ostringstream oss;
        oss.precision(6);
        oss << "{\"t\":" << now_s
            << ",\"stance_valid\":" << (out.stance_valid ? 1 : 0)
            << ",\"mode\":\"" << heavy_planner_->params().stance_mode << "\""
            << ",\"yaw_st\":" << cmd_yaw
            << ",\"pitch_st\":" << cmd_pitch
            << ",\"yaw_act\":" << actual_yaw_math
            << ",\"pitch_act\":" << actual_pitch
            << ",\"settled\":" << (out.settled ? 1 : 0)
            << ",\"win\":" << (out.window_open ? 1 : 0)
            << ",\"fire\":" << (fire ? 1 : 0)
            << ",\"w_err_mm\":" << (out.best_plate >= 0 ? out.best_w_err * 1000.0 : 0.0)
            << ",\"z_err_mm\":" << (out.best_plate >= 0 ? out.best_z_err * 1000.0 : 0.0)
            << ",\"fly_time_ms\":" << out.best_fly_time * 1000.0
            << ",\"eta_s\":" << out.next_window_eta
            << ",\"heat\":" << out.heat
            << ",\"shots\":" << out.total_shots
            << ",\"windows\":" << out.window_count
            << ",\"win_avg_ms\":" << out.avg_window_duration_ms
            << ",\"win_last_ms\":" << out.last_window_duration_ms
            << ",\"tracking\":" << (msg->tracking ? 1 : 0)
            << ",\"spin_locked\":" << (m.spin_locked ? 1 : 0)
            << ",\"stamp_age_ms\":" << ((now_s - m.stamp) * 1000.0)
            << ",\"best_idx\":" << out.best_plate
            << ",\"cx\":" << m.xc
            << ",\"cy\":" << m.yc
            << ",\"za\":" << m.za
            << ",\"v_yaw\":" << m.v_yaw
            << ",\"model_yaw\":" << m.phase_yaw
            << ",\"dz1\":" << m.dz[1]
            << ",\"dz2\":" << m.dz[2] << "}";
        std_msgs::msg::String s;
        s.data = oss.str();
        heavy_debug_pub_->publish(s);
    }

    RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "重装前哨站[%s] 预瞄 yaw=%.2f° pitch=%.2f° 实际偏差 yaw=%.2f° pitch=%.2f° 驻留=%d 窗口均长=%.0fms 累计击发=%llu",
        heavy_planner_->params().stance_mode.c_str(),
        out.stance_yaw * 180.0 / M_PI, out.stance_pitch * 180.0 / M_PI,
        rm_auto_aim::heavy::shortestAngularDistance(actual_yaw_math, out.stance_yaw) * 180.0 / M_PI,
        (actual_pitch - out.stance_pitch) * 180.0 / M_PI,
        out.settled ? 1 : 0, out.avg_window_duration_ms,
        static_cast<unsigned long long>(out.total_shots));
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<GimbalControllerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
