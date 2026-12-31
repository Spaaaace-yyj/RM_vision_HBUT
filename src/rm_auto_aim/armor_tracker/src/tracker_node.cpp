// Copyright 2022 Chen Jun
#include "armor_tracker/tracker_node.hpp"
#include "armor_tracker/outpost_tracker.hpp"

// STD
#include <memory>
#include <vector>

namespace rm_auto_aim
{
ArmorTrackerNode::ArmorTrackerNode(const rclcpp::NodeOptions & options)
: Node("armor_tracker", options)
{
  RCLCPP_INFO(this->get_logger(), "Starting TrackerNode!");

  // Maximum allowable armor distance in the XOY plane
  max_armor_distance_ = this->declare_parameter("max_armor_distance", 10.0);

  // Tracker
  double max_match_distance = this->declare_parameter("tracker.max_match_distance", 0.15);
  double max_match_yaw_diff = this->declare_parameter("tracker.max_match_yaw_diff", 1.0);
  tracker_ = std::make_unique<Tracker>(max_match_distance, max_match_yaw_diff);
  tracker_->tracking_thres = this->declare_parameter("tracker.tracking_thres", 5);
  lost_time_thres_ = this->declare_parameter("tracker.lost_time_thres", 0.3);
  base_max_match_distance_ = max_match_distance;
  base_max_match_yaw_diff_ = max_match_yaw_diff;
  base_tracking_thres_ = tracker_->tracking_thres;

  // ===== 2027 新装甲（点阵屏）跟踪参数 =====
  // 默认 new_armor_mode=false：旧四板/前哨站行为不变；仿真里勾选 NEW ARMOR 时
  // 由 /sim/new_armor_enabled（latched）自动切到新装甲跟踪；实车可设 new_armor_mode:=true。
  new_armor_mode_ = this->declare_parameter("new_armor_mode", false);
  new_armor_match_distance_ = this->declare_parameter("new_armor.max_match_distance", 0.40);
  new_armor_match_yaw_diff_ = this->declare_parameter("new_armor.max_match_yaw_diff", 1.2);
  new_armor_tracking_thres_ = this->declare_parameter("new_armor.tracking_thres", 1);
  new_armor_lost_time_thres_ = this->declare_parameter("new_armor.lost_time_thres", 0.8);
  new_armor_fixed_radius_ = this->declare_parameter("new_armor.fixed_radius", 0.2);
  new_armor_r_azimuth_ = this->declare_parameter("new_armor.ekf.r_azimuth", 3e-4);
  new_armor_r_pitch_ = this->declare_parameter("new_armor.ekf.r_pitch", 5e-4);
  new_armor_r_distance_base_ = this->declare_parameter("new_armor.ekf.r_distance_base", 0.05);
  new_armor_r_yaw_base_ = this->declare_parameter("new_armor.ekf.r_yaw_base", 0.03);
  new_armor_robust_range_gate_ = this->declare_parameter("new_armor.robust.range_gate", 0.20);
  new_armor_robust_yaw_gate_ = this->declare_parameter("new_armor.robust.yaw_gate", 0.50);
  new_armor_robust_pos_gate_ = this->declare_parameter("new_armor.robust.pos_gate", 0.15);
  new_armor_robust_lateral_gate_ = this->declare_parameter("new_armor.robust.lateral_gate", 0.15);
  new_armor_min_detect_time_ = this->declare_parameter("new_armor.min_detect_time", 0.7);
  new_armor_q_xyz_ = this->declare_parameter("new_armor.ekf.sigma2_q_xyz", -1.0);
  new_armor_q_yaw_ = this->declare_parameter("new_armor.ekf.sigma2_q_yaw", -1.0);

  // 前哨站专用跟踪器（三块不同高度装甲板绕同一竖直轴旋转）
  // 常驻创建：运行中可跟随仿真器靶标开关切换，无需重启节点。
  outpost_mode_ = this->declare_parameter("outpost_mode", false);
  outpost_heavy_mode_ = this->declare_parameter("outpost_heavy_mode", false);
  outpost_tracker_ = std::make_unique<OutpostTracker>(
    max_match_distance, max_match_yaw_diff,
    tracker_->tracking_thres, static_cast<int>(lost_time_thres_ * 25));//让状态掉慢一点 从10改成25 只是先试试～
  if (outpost_mode_) {
    RCLCPP_INFO(this->get_logger(), "前哨站跟踪模式已启用（outpost_mode=true）");
  }

  // ===== 跟随仿真器靶标开关（与 detector 同一套规则）=====
  sim_armor_enabled_ = !outpost_mode_;
  sim_outpost_enabled_ = outpost_mode_;
  sim_new_armor_enabled_ = new_armor_mode_;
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
    sim_new_armor_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/sim/new_armor_enabled", sim_qos,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        sim_new_armor_enabled_ = msg->data;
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
          RCLCPP_INFO(this->get_logger(), "重装前哨站模式（跟踪侧）切换为 %s",
                      outpost_heavy_mode_ ? "ON" : "OFF");
          continue;
        }
        if (p.get_name() == "new_armor_mode") {
          const bool want = p.as_bool();
          if (want == new_armor_mode_) continue;
          new_armor_mode_ = want;
          if (want) outpost_mode_ = false;
          applyNewArmorMode(want);
          RCLCPP_INFO(this->get_logger(), "跟踪模式手动切换为 %s",
                      new_armor_mode_ ? "NEW_ARMOR" : (outpost_mode_ ? "OUTPOST" : "ARMOR"));
          continue;
        }
        if (p.get_name() != "outpost_mode") continue;
        const bool want = p.as_bool();
        if (want == outpost_mode_) continue;
        outpost_mode_ = want;
        if (want) new_armor_mode_ = false;
        RCLCPP_INFO(this->get_logger(), "跟踪模式手动切换为 %s",
                    want ? "OUTPOST" : "ARMOR");
      }
      return result;
    });

  // EKF
  // 11D whole-robot model
  // state: xc, v_xc, yc, v_yc, za, v_za, yaw, v_yaw, r, l, h
  //   l = r2 - r1, h = z2 - z1
  // measurement is generated per observed armor in Tracker:
  //   z = [ypd_yaw, ypd_pitch, ypd_distance, armor_yaw]
  // f - Process function
  auto f = [this](const Eigen::VectorXd & x) {
    Eigen::VectorXd x_new = x;
    x_new(0) += x(1) * dt_;
    x_new(2) += x(3) * dt_;
    x_new(4) += x(5) * dt_;
    x_new(6) = limitRad(x(6) + x(7) * dt_);
    return x_new;
  };

  // J_f - Jacobian of process function
  auto j_f = [this](const Eigen::VectorXd &) {
    Eigen::MatrixXd f(11, 11);
    // clang-format off
    f <<  1,   dt_, 0,   0,   0,   0,   0,   0,   0,   0,   0,
          0,   1,   0,   0,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   1,   dt_, 0,   0,   0,   0,   0,   0,   0,
          0,   0,   0,   1,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   1,   dt_, 0,   0,   0,   0,   0,
          0,   0,   0,   0,   0,   1,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   1,   dt_, 0,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   1,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   1,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   1,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   1;
    // clang-format on
    return f;
  };

  // h / J_h are dummies. 11D EKF 的观测函数依赖装甲板 id，实际在 Tracker::updateOneArmor() 中传入。
  auto h = [](const Eigen::VectorXd &) {
    return Eigen::VectorXd::Zero(4);
  };
  auto j_h = [](const Eigen::VectorXd &) {
    return Eigen::MatrixXd::Zero(4, 11);
  };

  // update_Q - process noise covariance matrix
  s2qxyz_ = declare_parameter("ekf.sigma2_q_xyz", 100.0);
  s2qyaw_ = declare_parameter("ekf.sigma2_q_yaw", 400.0);
  base_s2qxyz_ = s2qxyz_;
  base_s2qyaw_ = s2qyaw_;

  // 前哨站跟踪器同样使用 CV 过程噪声（之前漏了这步，
  // 导致圆心/yaw 估计抖动极大、云台按错误 yaw 追板越追越偏）
  if (outpost_tracker_) {
    outpost_tracker_->setProcessNoise(
      s2qxyz_, s2qyaw_, 0.02,
      declare_parameter("outpost_v_yaw", 0.8 * M_PI));
    // 前哨站专用更新门限。四板用的是 tracker.max_match_distance，是另一个参数，
    // 这里单独起一个名字，保证调前哨站不会连带改到四板。
    // 前哨站专用更新门限。四板用的是 tracker.max_match_distance，是另一个参数，
    // 这里单独起一个名字，保证调前哨站不会连带改到四板。
    // 这个参数必须和 params.yaml 一致，否则 header 里的默认值永远是摆设。
    outpost_tracker_->setPositionGate(
      declare_parameter("outpost_match_distance", 0.3));
    // 检测态的入场门限故意放松，先让跟踪锁上，之后再用上面那个窄门限守住
    outpost_tracker_->setAcquireGate(
      declare_parameter("outpost_acquire_distance", 1.0));
    // 强制转速需要板朝向可信，我们那边朝向基本是噪声，默认先关着
    outpost_tracker_->setFixSpin(declare_parameter("outpost_fix_spin", false));
    // 转向符号。零表示自动判定，正负表示手动指定，实际场上方向两向都可能。
    outpost_tracker_->setSpinSign(declare_parameter("outpost_spin_sign", 0.0));
  }
  auto u_q = [this]() {
    Eigen::MatrixXd q = Eigen::MatrixXd::Zero(11, 11);
    const double t = dt_;
    const double v1 = s2qxyz_;
    const double v2 = s2qyaw_;

    const double a = std::pow(t, 4) / 4.0;
    const double b = std::pow(t, 3) / 2.0;
    const double c = std::pow(t, 2);

    auto fill_cv_noise = [&](int pos, int vel, double var) {
      q(pos, pos) = a * var;
      q(pos, vel) = b * var;
      q(vel, pos) = b * var;
      q(vel, vel) = c * var;
    };

    fill_cv_noise(0, 1, v1);  // x / vx
    fill_cv_noise(2, 3, v1);  // y / vy
    fill_cv_noise(4, 5, v1);  // z / vz
    fill_cv_noise(6, 7, v2);  // yaw / v_yaw

    // r, l, h 复刻开源：过程噪声为 0，主要靠观测修正。
    return q;
  };

  // update_R is dummy. 11D EKF 使用 Tracker 内部的 ypda 动态 R。
  auto u_r = [](const Eigen::VectorXd &) {
    return Eigen::MatrixXd::Identity(4, 4);
  };

  // P - error estimate covariance matrix. 真正初始化时 Tracker::initEKF() 会按目标类型重置 P。
  Eigen::DiagonalMatrix<double, 11> p0;
  p0.setIdentity();
  tracker_->ekf = ExtendedKalmanFilter{f, h, j_f, j_h, u_q, u_r, p0};

  // Subscriber with tf2 message_filter
  // tf2 relevant
  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  // Create the timer interface before call to waitForTransform,
  // to avoid a tf2_ros::CreateTimerInterfaceException exception
  auto timer_interface = std::make_shared<tf2_ros::CreateTimerROS>(
    this->get_node_base_interface(), this->get_node_timers_interface());
  tf2_buffer_->setCreateTimerInterface(timer_interface);
  tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
  // subscriber and filter
  armors_sub_.subscribe(this, "/detector/armors", rmw_qos_profile_sensor_data);
  target_frame_ = this->declare_parameter("target_frame", "odom");
  tf2_filter_ = std::make_shared<tf2_filter>(
    armors_sub_, *tf2_buffer_, target_frame_, 10, this->get_node_logging_interface(),
    this->get_node_clock_interface(), std::chrono::duration<int>(1));
  // Register a callback with tf2_ros::MessageFilter to be called when transforms are available
  tf2_filter_->registerCallback(&ArmorTrackerNode::armorsCallback, this);

  // Measurement publisher (for debug usage)
  info_pub_ = this->create_publisher<auto_aim_interfaces::msg::TrackerInfo>("/tracker/info", 10);

  // Publisher
  target_pub_ = this->create_publisher<auto_aim_interfaces::msg::Target>(
    "/tracker/target", rclcpp::SensorDataQoS());

  debug_tracker_pub_ = this->create_publisher<auto_aim_interfaces::msg::DebugTracker>(
    "/debug/tracker", rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile());

  // Visualization Marker Publisher
  // See http://wiki.ros.org/rviz/DisplayTypes/Marker
  position_marker_.ns = "position";
  position_marker_.type = visualization_msgs::msg::Marker::SPHERE;
  position_marker_.scale.x = position_marker_.scale.y = position_marker_.scale.z = 0.1;
  position_marker_.color.a = 1.0;
  position_marker_.color.g = 1.0;
  linear_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
  linear_v_marker_.ns = "linear_v";
  linear_v_marker_.scale.x = 0.03;
  linear_v_marker_.scale.y = 0.05;
  linear_v_marker_.color.a = 1.0;
  linear_v_marker_.color.r = 1.0;
  linear_v_marker_.color.g = 1.0;
  angular_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
  angular_v_marker_.ns = "angular_v";
  angular_v_marker_.scale.x = 0.03;
  angular_v_marker_.scale.y = 0.05;
  angular_v_marker_.color.a = 1.0;
  angular_v_marker_.color.b = 1.0;
  angular_v_marker_.color.g = 1.0;
  armor_marker_.ns = "armors";
  armor_marker_.type = visualization_msgs::msg::Marker::CUBE;
  armor_marker_.scale.x = 0.03; //厚度
  armor_marker_.scale.z = 0.125;  //0.125
  armor_marker_.color.a = 1.0;
  armor_marker_.color.r = 1.0;
  marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/tracker/marker", 10);

  // 前哨站的传播和发布走固定频率，不挂在检测回调上。
  // 检测输出间隔实测中位三十八毫秒、尾部五百多毫秒，跟着它走的话框会停一下再猛冲。
  // 这里按一百赫兹，用仿真时间算步长，仿真慢于实时也不会偏。
  outpost_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(10), [this]() { outpostTimerCallback(); });

  // 初始模式：new_armor_mode=true（实车/launch 指定）时启用新装甲跟踪
  if (new_armor_mode_) {
    applyNewArmorMode(true);
    RCLCPP_INFO(this->get_logger(), "新装甲跟踪模式已启用（new_armor_mode=true）");
  }
}

// 跟随仿真器靶标开关：只有"恰好勾选一个"时才切换模式。
// 两个都勾（场景里同时有四板和前哨站）或都不勾时保持原模式。
void ArmorTrackerNode::applyTargetMode(bool armor_on, bool outpost_on)
{
  // 2027 新装甲优先：仿真里勾 NEW ARMOR 时 /sim/armor_enabled 同样为 true，
  // 必须先看 /sim/new_armor_enabled（与 detector 的规则一致）。
  if (sim_new_armor_enabled_) {
    if (armor_on && outpost_on) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "NEW ARMOR 与旧 ARMOR/OUTPOST 同时启用，优先使用新装甲跟踪");
    }
    if (new_armor_mode_ && !outpost_mode_) return;
    new_armor_mode_ = true;
    outpost_mode_ = false;
    applyNewArmorMode(true);
    this->set_parameter(rclcpp::Parameter("outpost_mode", false));
    this->set_parameter(rclcpp::Parameter("new_armor_mode", true));
    RCLCPP_INFO(this->get_logger(), "跟踪模式已切换为 NEW_ARMOR（跟随仿真器靶标开关）");
    return;
  }

  if (armor_on == outpost_on) {
    if (armor_on) {
      RCLCPP_WARN(this->get_logger(),
                  "ARMOR 与 OUTPOST 同时启用，跟踪模式保持不变（%s）",
                  new_armor_mode_ ? "NEW_ARMOR" : (outpost_mode_ ? "OUTPOST" : "ARMOR"));
    }
    return;
  }
  const bool want_outpost = outpost_on;
  if (want_outpost == outpost_mode_ && !new_armor_mode_) return;
  const bool was_new = new_armor_mode_;
  new_armor_mode_ = false;
  outpost_mode_ = want_outpost;
  if (was_new) applyNewArmorMode(false);
  // 同步刷新参数存储，这样 ros2 param get 看到的就是真实生效的模式
  this->set_parameter(rclcpp::Parameter("outpost_mode", want_outpost));
  this->set_parameter(rclcpp::Parameter("new_armor_mode", false));
  RCLCPP_INFO(this->get_logger(), "跟踪模式已切换为 %s（跟随仿真器靶标开关）",
              want_outpost ? "OUTPOST" : "ARMOR");
}

// 应用/回退新装甲跟踪配置。两种模式共用同一个 Tracker 实例，切换时重置状态机，
// 下一帧检测重新 init（不会把旧模式的跟踪状态带进新目标）。
void ArmorTrackerNode::applyNewArmorMode(bool on)
{
  if (!tracker_) return;
  if (on) {
    tracker_->setNewArmorMode(true);
    tracker_->setMatchParams(new_armor_match_distance_, new_armor_match_yaw_diff_);
    tracker_->tracking_thres = new_armor_tracking_thres_;
    tracker_->setNewArmorFixedRadius(new_armor_fixed_radius_);
    tracker_->setNewArmorNoise(
      new_armor_r_azimuth_, new_armor_r_pitch_, new_armor_r_distance_base_,
      new_armor_r_yaw_base_);
    tracker_->setNewArmorRobustGates(new_armor_robust_range_gate_, new_armor_robust_yaw_gate_);
    tracker_->setNewArmorPosGate(new_armor_robust_pos_gate_);
    tracker_->setNewArmorLateralGate(new_armor_robust_lateral_gate_);
    tracker_->setNewArmorMinDetectTime(new_armor_min_detect_time_);
    if (new_armor_q_xyz_ > 0.0) s2qxyz_ = new_armor_q_xyz_;
    if (new_armor_q_yaw_ > 0.0) s2qyaw_ = new_armor_q_yaw_;
  } else {
    tracker_->setNewArmorMode(false);
    tracker_->setMatchParams(base_max_match_distance_, base_max_match_yaw_diff_);
    tracker_->tracking_thres = base_tracking_thres_;
    tracker_->setNewArmorFixedRadius(-1.0);
    const MeasurementNoiseParams def;
    tracker_->setNewArmorNoise(
      def.r_azimuth, def.r_pitch, def.r_distance_base, def.r_yaw_base);
    s2qxyz_ = base_s2qxyz_;
    s2qyaw_ = base_s2qyaw_;
  }
  tracker_->reset();
}

void ArmorTrackerNode::armorsCallback(const auto_aim_interfaces::msg::Armors::SharedPtr armors_msg)
{
  // Tranform armor position from image frame to world coordinate

  //debug
  auto_aim_interfaces::msg::DebugTracker debug_msg;

  for (auto & armor : armors_msg->armors) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = armors_msg->header;
    ps.pose = armor.pose;
    try {
      armor.pose = tf2_buffer_->transform(ps, target_frame_).pose;
    } catch (const tf2::ExtrapolationException & ex) {
      RCLCPP_ERROR(get_logger(), "Error while transforming %s", ex.what());
      return;
    }
  }

  // Filter abnormal armors
  //排除Z轴过高的装甲板
  armors_msg->armors.erase(
    std::remove_if(
      armors_msg->armors.begin(), armors_msg->armors.end(),
      [this](const auto_aim_interfaces::msg::Armor & armor) {
        return abs(armor.pose.position.z) > 1.2 ||
               Eigen::Vector2d(armor.pose.position.x, armor.pose.position.y).norm() >
                 max_armor_distance_;
      }),
    armors_msg->armors.end());

  // Init message
  auto_aim_interfaces::msg::TrackerInfo info_msg;
  auto_aim_interfaces::msg::Target target_msg;
  rclcpp::Time time = armors_msg->header.stamp;
  target_msg.header.stamp = time;
  target_msg.header.frame_id = target_frame_;

  // ===== 2027 新装甲路径：检测回调只做 EKF 融合，发布交给固定频率定时器 =====
  // 检测只有 5-10 fps 且图像延迟 0.2-0.3 s，若目标只在检测帧发布，云台会在两帧
  // 之间拿旧瞄准点连射（板已经转走）。定时器把 EKF 状态外推到当前时刻再发布。
  if (new_armor_mode_ && tracker_) {
    if (tracker_->tracker_state == Tracker::LOST) {
      if (!armors_msg->armors.empty()) {
        tracker_->init(armors_msg);
      }
      last_time_ = time;
      last_armor_stamp_sec_ = time.seconds();
      return;
    }
    dt_ = std::max((time - last_time_).seconds(), 1e-3);
    tracker_->lost_thres =
      std::max(1, static_cast<int>(new_armor_lost_time_thres_ / dt_));
    tracker_->current_dt_ = dt_;
    tracker_->update(armors_msg);

    info_msg.position_diff = tracker_->info_position_diff;
    info_msg.yaw_diff = (tracker_->info_yaw_diff) * (180 / M_PI);
    info_msg.position.x = tracker_->tracked_armor.pose.position.x;
    info_msg.position.y = tracker_->tracked_armor.pose.position.y;
    info_msg.position.z = tracker_->tracked_armor.pose.position.z;
    info_msg.yaw = tracker_->measurement.size() >= 4
                     ? (tracker_->measurement(3)) * (180 / M_PI) : 0.0;
    info_pub_->publish(info_msg);

    if (!tracker_->last_match_ok && !armors_msg->armors.empty()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "新装甲未匹配(几何): armors=%d best_pos_diff=%.3f m best_yaw_diff=%.3f rad "
        "gate=(%.2f m, %.2f rad) state=%d",
        tracker_->last_candidate_num, tracker_->last_best_pos_diff,
        tracker_->last_best_yaw_diff, new_armor_match_distance_,
        new_armor_match_yaw_diff_, static_cast<int>(tracker_->tracker_state));
    }
    last_time_ = time;
    last_armor_stamp_sec_ = time.seconds();
    return;
  }

  // ===== 前哨站路径：使用专用 OutpostTracker（三块不同高度板）=====
  if (outpost_mode_ && outpost_tracker_) {
    // 这里只做融合，发布交给固定频率的定时器。检测断帧的时候框照样按预测走。
    // 丢锁之后只要这一帧看到板就重建状态。原来这里还要求从未初始化过，
    // 而 initialized_ 置真之后没有任何地方复位，于是第一次初始化之后永远
    // 不会再重建，状态一旦漂出门限就永久卡死，只能重启节点。
    // 重建限频两百毫秒，既跟得上目标，又不会拿单帧噪声当基准。
    if (outpost_tracker_->tracker_state == Tracker::LOST && !armors_msg->armors.empty()) {
      const rclcpp::Time now_time = this->now();
      if (last_outpost_init_.nanoseconds() == 0 ||
        (now_time - last_outpost_init_).seconds() > 0.2)
      {
        outpost_tracker_->init(armors_msg);
        last_outpost_init_ = now_time;
      } else {
        outpost_tracker_->update(armors_msg);
      }
    } else {
      outpost_tracker_->update(armors_msg);
    }
    last_time_ = time;
    return;
  }

  // Update tracker
  if (tracker_->tracker_state == Tracker::LOST) {
    tracker_->init(armors_msg);
    target_msg.tracking = false;
  } else {
    dt_ = (time - last_time_).seconds();
    tracker_->lost_thres = static_cast<int>(lost_time_thres_ / dt_);

    //自适应半径过程噪声协方差
    // s2qr_ = computeQr(tracker_->target_state(7));

    tracker_->update(armors_msg);
    // Publish Info
    info_msg.position_diff = tracker_->info_position_diff;
    info_msg.yaw_diff = (tracker_->info_yaw_diff) * (180 / M_PI);
    info_msg.position.x = tracker_->tracked_armor.pose.position.x;
    info_msg.position.y = tracker_->tracked_armor.pose.position.y;
    info_msg.position.z = tracker_->tracked_armor.pose.position.z;
    info_msg.yaw = tracker_->measurement.size() >= 4 ? (tracker_->measurement(3)) * (180 / M_PI) : 0.0;
    info_pub_->publish(info_msg);

    if (tracker_->tracker_state == Tracker::DETECTING) {
      target_msg.tracking = false;
    } else if (
      tracker_->tracker_state == Tracker::TRACKING ||
      tracker_->tracker_state == Tracker::TEMP_LOST) {
      target_msg.tracking = true;
      // Fill target message
      const auto & state = tracker_->target_state;
      target_msg.id = tracker_->tracked_id;
      target_msg.armors_num = static_cast<int>(tracker_->tracked_armors_num);
      target_msg.position.x = state(0);
      target_msg.velocity.x = state(1);
      target_msg.position.y = state(2);
      target_msg.velocity.y = state(3);
      target_msg.position.z = state(4);
      target_msg.velocity.z = state(5);
      target_msg.yaw = state(6);
      target_msg.v_yaw = state(7);
      target_msg.radius_1 = state(8);
      target_msg.radius_2 = state(8) + state(9);
      target_msg.dz = state(10);
      // 四板是两大小交替，高度只有低高两组，按板序号摊开给成四个
      target_msg.dz_list = {0.0, target_msg.dz, 0.0, target_msg.dz};
      target_msg.type = tracker_->tracked_armor.type;
    }
  }

  last_time_ = time;

  target_pub_->publish(target_msg);

  publishMarkers(target_msg);
}

void ArmorTrackerNode::outpostTimerCallback()
{
  if (new_armor_mode_ && tracker_) {
    newArmorTimerCallback();
    return;
  }
  if (!outpost_mode_ || !outpost_tracker_) {
    return;
  }

  const rclcpp::Time now = this->now();
  double dt = 0.01;
  if (last_propagate_time_.nanoseconds() > 0) {
    dt = (now - last_propagate_time_).seconds();
    if (dt <= 0.0 || dt > 0.5) {
      dt = 0.01;  // 时间跳变或者刚启动，用一个保守值
    }
  }
  last_propagate_time_ = now;

  outpost_tracker_->propagate(dt);

  auto_aim_interfaces::msg::Target target_msg;
  target_msg.header.stamp = now;
  target_msg.header.frame_id = target_frame_;
  // 未锁定时不要填目标内容，和四板保持一致。
  // fillTargetMsg 会把 armors_num 填成 3，云的瞄准块只在 armors_num 大于零时才执行，
  // 填了就等于让云台对着一个退化状态的位置去瞄——实测位置会发成零点二一米，
  // 云台就停在那儿不动也不开火，看起来就是卡住。
  // 四板在 LOST 时只置 tracking 为假、armors_num 保持零，云台自然不动作。
  // 转向还没锁定之前也不发目标。云台一动相机位置就变，观测跟着乱，
  // 方向就更判不出来了。让它先稳住，攒够换板次数定下转向再开始跟。
  if (outpost_heavy_mode_) {
    // 重装预瞄驻留模式：云台站桩不需要等转向判出来才预瞄。只要圆心和相位初始化过、
    // 没掉进 LOST，就把位置与模型参数发给云台用于预瞄；只有方向锁定后才把 tracking
    // 置为 true，云台看到 tracking=false 只转预瞄角、绝不开火。
    const bool center_ready = outpost_tracker_->initialized() &&
      outpost_tracker_->tracker_state != Tracker::LOST;
    if (center_ready) {
      outpost_tracker_->fillTargetMsg(target_msg);
      target_msg.tracking = outpost_tracker_->directionLocked();
    } else {
      target_msg.tracking = false;
      target_msg.armors_num = 0;
    }
    target_msg.type = outpost_tracker_->tracked_armor.type;
  } else if (outpost_tracker_->tracker_state == Tracker::LOST || !outpost_tracker_->directionLocked()) {
    target_msg.tracking = false;  // armors_num 保持零，云台整块跳过
  } else {
    outpost_tracker_->fillTargetMsg(target_msg);
    target_msg.type = outpost_tracker_->tracked_armor.type;
  }

  target_pub_->publish(target_msg);

  // 标记降到三十赫兹。目标消息要一百赫兹给云台算提前量，但 marker 只是给人看的，
  // 一百赫兹发 RViz 会明显拖。注意不能影响上面的目标发布。
  if (++marker_tick_ % 3 == 0) {
    publishMarkers(target_msg);
  }
}

// 新装甲固定频率发布：EKF 状态在 last_time_（最近检测帧的图像时间戳），
// 这里用常速度模型外推到 now 再发，补偿检测间隔 + 图像/处理延迟。
// 目标 100 Hz，云台侧拿到的是"当前时刻"的目标状态，再按自身弹道解算做提前量。
void ArmorTrackerNode::newArmorTimerCallback()
{
  const rclcpp::Time now = this->now();
  auto_aim_interfaces::msg::Target target_msg;
  target_msg.header.stamp = now;
  target_msg.header.frame_id = target_frame_;
  target_msg.new_armor = true;

  // 注意：header 里的时间戳直接构造 rclcpp::Time 是 SYSTEM 时钟类型，不能和
  // use_sim_time 下的 now()（ROS 时钟）相减；用秒值相减避免时钟类型冲突。
  const double now_sec = now.seconds();
  const double age = last_armor_stamp_sec_ > 0.0 ? (now_sec - last_armor_stamp_sec_) : 1e9;

  // 检测彻底断流（没有新的 Armors 消息）时主动判丢，避免拿很旧的预测继续开火
  if (tracker_->tracker_state != Tracker::LOST && age > new_armor_lost_time_thres_) {
    tracker_->tracker_state = Tracker::LOST;
  }

  if (tracker_->tracker_state == Tracker::TRACKING ||
    tracker_->tracker_state == Tracker::TEMP_LOST)
  {
    const auto & state = tracker_->target_state;
    const double ext = std::clamp(age, 0.0, 1.0);
    target_msg.tracking = true;
    target_msg.id = tracker_->tracked_id;
    target_msg.armors_num = static_cast<int>(tracker_->tracked_armors_num);
    target_msg.position.x = state(0) + state(1) * ext;
    target_msg.velocity.x = state(1);
    target_msg.position.y = state(2) + state(3) * ext;
    target_msg.velocity.y = state(3);
    target_msg.position.z = state(4) + state(5) * ext;
    target_msg.velocity.z = state(5);
    target_msg.yaw = limitRad(state(6) + state(7) * ext);
    target_msg.v_yaw = state(7);
    target_msg.radius_1 = state(8);
    target_msg.radius_2 = state(8) + state(9);
    target_msg.dz = state(10);
    target_msg.dz_list = {0.0, target_msg.dz, 0.0, target_msg.dz};
    target_msg.type = tracker_->tracked_armor.type;
  } else {
    target_msg.tracking = false;
    target_msg.armors_num = 0;
  }

  target_pub_->publish(target_msg);
  if (++marker_tick_ % 3 == 0) {
    publishMarkers(target_msg);
  }
}

void ArmorTrackerNode::publishMarkers(const auto_aim_interfaces::msg::Target & target_msg)
{
  position_marker_.header = target_msg.header;
  linear_v_marker_.header = target_msg.header;
  angular_v_marker_.header = target_msg.header;
  armor_marker_.header = target_msg.header;

  visualization_msgs::msg::MarkerArray marker_array;
  if (target_msg.tracking) {
    double yaw = target_msg.yaw, r1 = target_msg.radius_1, r2 = target_msg.radius_2;
    double xc = target_msg.position.x, yc = target_msg.position.y, za = target_msg.position.z;
    double vx = target_msg.velocity.x, vy = target_msg.velocity.y, vz = target_msg.velocity.z;
    double dz = target_msg.dz;

    position_marker_.action = visualization_msgs::msg::Marker::ADD;
    position_marker_.pose.position.x = xc;
    position_marker_.pose.position.y = yc;
    position_marker_.pose.position.z = za + dz / 2;

    linear_v_marker_.action = visualization_msgs::msg::Marker::ADD;
    linear_v_marker_.points.clear();
    linear_v_marker_.points.emplace_back(position_marker_.pose.position);
    geometry_msgs::msg::Point arrow_end = position_marker_.pose.position;
    arrow_end.x += vx;
    arrow_end.y += vy;
    arrow_end.z += vz;
    linear_v_marker_.points.emplace_back(arrow_end);


    angular_v_marker_.action = visualization_msgs::msg::Marker::ADD;
    angular_v_marker_.points.clear();
    angular_v_marker_.points.emplace_back(position_marker_.pose.position);
    arrow_end = position_marker_.pose.position;
    arrow_end.z += target_msg.v_yaw / M_PI;
    angular_v_marker_.points.emplace_back(arrow_end);

    armor_marker_.action = visualization_msgs::msg::Marker::ADD;
    //宽度
    armor_marker_.scale.y = tracker_->tracked_armor.type == "small" ? 0.135 : 0.23; //0.135
    bool is_current_pair = true;
    size_t a_n = target_msg.armors_num;
    geometry_msgs::msg::Point p_a;
    double r = 0;
    for (size_t i = 0; i < a_n; i++) {
      double tmp_yaw = yaw + i * (2 * M_PI / a_n);
      // Only 4 armors has 2 radius and height
      if (a_n == 4) {
        r = is_current_pair ? r1 : r2;
        is_current_pair = !is_current_pair;
      } else {
        r = r1;
      }
      // 高度优先用逐板偏移。四板给的是两组交替，前哨站给的是三块各不同，
      // 老的单标量 dz 只够四板用，前哨站三块会被画成同一高度。
      if (i < target_msg.dz_list.size()) {
        p_a.z = za + target_msg.dz_list[i];
      } else {
        p_a.z = za;
      }
      p_a.x = xc - r * cos(tmp_yaw);
      p_a.y = yc - r * sin(tmp_yaw);

      armor_marker_.id = i;
      armor_marker_.pose.position = p_a;
      tf2::Quaternion q;
      q.setRPY(0, target_msg.id == "outpost" ? -0.26 : 0.26, tmp_yaw);
      armor_marker_.pose.orientation = tf2::toMsg(q);
      marker_array.markers.emplace_back(armor_marker_);
    }
  } else {
    position_marker_.action = visualization_msgs::msg::Marker::DELETE;
    linear_v_marker_.action = visualization_msgs::msg::Marker::DELETE;
    angular_v_marker_.action = visualization_msgs::msg::Marker::DELETE;

    armor_marker_.action = visualization_msgs::msg::Marker::DELETE;
    marker_array.markers.emplace_back(armor_marker_);
  }

  marker_array.markers.emplace_back(position_marker_);
  marker_array.markers.emplace_back(linear_v_marker_);
  marker_array.markers.emplace_back(angular_v_marker_);
  marker_pub_->publish(marker_array);
}

double ArmorTrackerNode::computeQr(double vyaw)
{
  double w = std::abs(vyaw);

  const double w1 = 0.5;
  const double w2 = 3.0;

  const double Qmin = 0.1;
  const double Qmax = 100.0;

  if (w <= w1) return Qmin;
  if (w >= w2) return Qmax;

  double t = (w - w1) / (w2 - w1);
  return Qmin + t * (Qmax - Qmin);
}


}  // namespace rm_auto_aim

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm_auto_aim::ArmorTrackerNode)
