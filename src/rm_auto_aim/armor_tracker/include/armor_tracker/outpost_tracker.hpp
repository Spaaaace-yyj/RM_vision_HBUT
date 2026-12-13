// 前哨站专用跟踪器
//
// 前哨站运动模型：三块装甲板绕同一竖直轴旋转，轨迹圆的圆心在地面投影重合：
//   - 三块板半径相同        固定常数 kRadius
//   - 三块板间隔 120°       angle_i = yaw + i * 2π/3
//   - 三块板高度各不相同     h_0 = 0, h_1 = +0.102, h_2 = +0.204（相对基准高度）
//   - 圆心高度固定（不上下运动）
//
// 与普通四板 EKF 的差别：
//   普通四板：r1/r2 两组半径 + za/za+dza 两组高度（大板与小板的差异）
//   前哨站  ：半径只有一个且写死；高度有三档，用 h1/h2 两个偏移量描述
//
// 半径不放进状态。单看一块板时半径不可观，交给滤波估会一路塌到几毫米，
// 圆心也跟着被带偏。半径本来就是机械尺寸，直接当常数用。
//
// 因此本 EKF 状态为 10 维：
//   [xc, vx, yc, vy, za, vz, yaw, v_yaw, h1, h2]
// 观测仍与普通 EKF 一致：[ypd_yaw, ypd_pitch, ypd_distance, armor_yaw]（4 维）

#ifndef ARMOR_TRACKER__OUTPOST_TRACKER_HPP_
#define ARMOR_TRACKER__OUTPOST_TRACKER_HPP_

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "armor_tracker/extended_kalman_filter.hpp"
#include "armor_tracker/tracker.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/target.hpp"

namespace rm_auto_aim
{
using auto_aim_interfaces::msg::Armor;
using auto_aim_interfaces::msg::Armors;
using auto_aim_interfaces::msg::Target;

class OutpostTracker
{
public:
  /// 前哨站固定几何参数（来自仿真模型，实际车体上以实测为准）
  static constexpr int kArmorsNum = 3;          ///< 装甲板数量
  static constexpr double kRadius = 0.2765;     ///< 旋转半径 [m]
  static constexpr double kH1 = 0.102;          ///< 板1 相对板0 的高度差 [m]
  static constexpr double kH2 = 0.204;          ///< 板2 相对板0 的高度差 [m]

  OutpostTracker(
    double max_match_distance, double max_match_yaw_diff,
    int tracking_thres, int lost_thres);

  /// 设置过程噪声参数（10 维匀速模型），必须在 init 之前调用
  void setProcessNoise(
    double sigma2_q_xyz, double sigma2_q_yaw, double dt, double initial_v_yaw = 0.0);

  /// 更新门限。预测的板位置和实测位置差超过这个值就丢掉本次观测，不喂给滤波器。
  /// 前哨站要比四板严得多，默认 0.1 米，四板用的是 max_match_distance，两者互不影响。
  void setPositionGate(double gate) { position_gate_ = gate; }

  /// 检测态用的宽门限，默认 1.0 米
  void setAcquireGate(double gate) { acquire_gate_ = gate; }

  /// 是否强制转速。默认关闭，因为判方向要用板朝向，而我们解出来的朝向基本是噪声，
  /// 判错方向比不判更糟。等朝向估计可信了再打开。
  void setFixSpin(bool on) { fix_spin_ = on; }

  // 只做时间传播，不融合观测。由节点的固定频率定时器调用。
  void propagate(double dt);

  // 转向锁定了没有。没锁定之前云台不能动，一动相机位置就变，观测不准。
  bool directionLocked() const { return spin_direction_ != 0; }

  // 首次初始化过没有。首次要建状态，之后丢锁只需要重新对齐，不能重建。
  bool initialized() const { return initialized_; }

  /// 转向符号。仿真里前哨站逆时针转，但本模型 yaw 的正方向与它相反，所以是 -1。
  /// 自动判方向依赖板朝向，而我们的朝向估计基本是噪声，判反了命中率直接归零，
  /// 所以做成参数，实测一下定死。
  void setSpinSign(double sign) { spin_sign_ = sign; }

  void init(const Armors::SharedPtr & armors_msg);
  void update(const Armors::SharedPtr & armors_msg);

  /// 把 EKF 状态填进 Target 消息（tracker_node 发布用）
  void fillTargetMsg(Target & msg) const;

  Tracker::State tracker_state = Tracker::LOST;
  std::string tracked_id;
  Eigen::VectorXd target_state;   ///< 10 维状态
  bool initialized_ = false;      ///< initEKF 跑过没有，没跑过不能预测

  // 发布出去的相位。自己按转速积分，再慢慢跟滤波器对齐。
  // 直接用滤波器的 yaw 会看到锯齿：一百赫兹的预测是平滑的，但十几赫兹的观测
  // 更新每帧往回拉一点，两者叠起来就是一段快一段慢。积分方式没有滞后，
  // 因为它本身就按正确转速在走，只是慢速纠正绝对相位。
  double pub_yaw_ = 0.0;

  // 锁定的圆心。前哨站钉在地上，圆心物理上不动，丢锁重新捕获时不该把它扔掉。
  bool center_locked_ = false;
  double locked_xc_ = 0.0;
  double locked_yc_ = 0.0;
  double locked_za_ = 0.0;

  Armor tracked_armor;

private:
  void initEKF(const Armor & a);
  bool updateOneArmor(const Armor & a);
  int matchArmorId(const Armor & a, const Eigen::VectorXd & x) const;
  int matchArmorIdByPos(const Armor & a, const Eigen::VectorXd & x) const;

  Eigen::Vector3d hArmorXYZ(const Eigen::VectorXd & x, int id) const;
  Eigen::Vector4d hArmorYPDA(const Eigen::VectorXd & x, int id) const;
  Eigen::MatrixXd hJacobian(const Eigen::VectorXd & x, int id) const;

  Eigen::Vector4d makeArmorYpdaMeasurement(const Armor & a) const;
  Eigen::Matrix4d makeYpdaMeasurementNoiseR(const Eigen::Vector3d & armor_xyz) const;

  static double limitRad(double angle);
  static double getRawYaw(const geometry_msgs::msg::Quaternion & q);

  // 转速方向判定。前哨站的转速大小是已知的，方向靠攒一批板朝向来投票。
  // 判出来之后直接把 v_yaw 写成正负常量，不再交给滤波去估。
  void calDirection(double orient_yaw);

  // 用滤波后的 yaw 序列反推转速。yaw 本身每帧都被观测约束，是可观的，
  // 但 v_yaw 作为状态却学不出来，因为滤波器不需要靠它就能预测下一步。
  // 所以这里单独算：取最近若干帧的 yaw 差分，去掉板号跳变那些异常值，取平均。
  void updateSpinFromYaw(double plate_azimuth);

  std::vector<double> yaw_history_;   // 最近若干帧的 yaw
  double frame_dt_ = 0.02;            // 实测帧间隔，从消息时间戳算出来
  double last_stamp_ = -1.0;          // 上一帧时间戳
  int direction_vote_ = 0;             // 板号轮换推出来的方向
  double estimated_spin_ = 0.0;        // 从 yaw 序列估出来的转速，带符号
  bool estimated_spin_valid_ = false;  // 估出来过没有
  int direction_vote_count_ = 0;       // 连续一致次数
  int spin_direction_ = 0;            // 1 逆时针，-1 顺时针，0 还没判出来
  std::vector<double> direction_data_;

  double position_gate_ = 0.8;        // 跟踪态门限 [m]，和参考实现一致
  double acquire_gate_ = 1.0;         // 检测态门限 [m]，放松好锁上
  bool fix_spin_ = false;             // 是否强制转速，默认关闭，让滤波器自己估
  double spin_sign_ = 0.0;            // 0 表示自动估转速，非零表示手动压住

  ExtendedKalmanFilter ekf_;

  double max_match_distance_;
  double max_match_yaw_diff_;
  int tracking_thres_;
  int lost_thres_;

  int detect_count_ = 0;
  double lost_time_ = 0.0;  // 连续丢失的累计时长

  // 由板号切换间隔估出来的转速。前哨站匀速转，板号每转一百二十度换一次，
  // 两次切换的时间间隔就决定了转速。这是唯一真正可观的速度信息，
  // 连续相位变化率在单板观测下是测不到的。
  double estimated_speed_ = 0.0;
  double last_switch_stamp_ = -1.0;  // 上次板号切换的时刻
  int switch_from_id_ = -1;          // 上次切换前的板号，用来识别跳走又跳回

  // 增量维护的板号。换板时加一或减一，不再每帧拿绝对高度去比。
  // 绝对高度会随底盘高度和 odom 漂移整体平移，只有相对跳变和高低顺序靠得住。
  int tracked_id_est_ = -1;          // 当前板号，负一表示还没锚定
  double last_meas_z_ = 0.0;
  mutable int last_id_ = -1;  ///< 上一帧板号，用于连续性约束         // 上一帧的实测高度
  double id_z_sum_[3] = {0.0, 0.0, 0.0};  // 每个板号的高度累计
  int id_z_cnt_[3] = {0, 0, 0};           // 每个板号的样本数
  int updateTrackedId(double z_meas, double az_meas);

  // 照四板的做法，用实测板朝向判板号。三块板间隔一百二十度，容差正负六十度，
  // 比四板的九十度间隔还宽松，朝向那点误差完全够用。
  int matchArmorIdByOrient(const Armor & a, const Eigen::VectorXd & x) const;

  double handover_z_[8] = {0.0};  // 每次换板时的实测高度，用来定转向
  double last_az_ = 0.0;          // 上一帧板相对圆心的方位角
  int az_vote_ = 0;               // 方位角投票推出来的转向

  // 用实测板相对圆心的方位角变化判转向。圆心现在准到几厘米，板位置精度毫米级，
  // 这个量的信噪比比朝向高一个数量级：朝向每帧只变 0.015 弧度，方位角每秒变 2.5 弧度。
  double last_az_pos_ = 0.0;
  bool last_az_valid_ = false;
  int az_pos_ = 0;
  int az_neg_ = 0;

  // 照抄参考实现的转向投票：攒三十帧板朝向，隔三帧比一次，跳变超过零点四弧度
  // 的当作折返丢掉，剩下的投票多数决。用朝向而不是方位角，是因为朝向不经过圆心，
  // 不受圆心误差影响；隔三帧比较能把真实转角放大三倍而噪声不放大。
  void voteSpinDirection(double orient_yaw);
  std::vector<double> dir_data_;
  int az_vote_count_ = 0;         // 连续同向票数
  int handover_count_ = 0;        // 累计换板次数

  int lost_count_ = 0;
  int mismatch_count_ = 0;            // 连续失配帧数，超过阈值只清转速和方向
  double last_yaw_ = 0.0;
  int last_model_id = -1;

  // 过程噪声参数（CV 模型，与四板 Tracker 相同形式）
  double s2qxyz_ = 30.0;             // 参数传进来但圆心不用它，见 outpost_tracker.cpp 的说明
  double s2qyaw_ = 10.0;
  // 参考实现在 25 Hz 下用 q_xy 0.01 q_z 0.001。我们是 100 Hz 预测，
  // 同一个 q 每秒的扩散只有四分之一，所以乘四换算过来。
  double q_xy_ = 0.04;               // 圆心平移过程噪声，前哨站钉在地上
  double q_z_ = 0.004;               // 高度过程噪声，比圆心还小
  double q_dz_ = 0.001;              // 两个高度差的过程噪声
  double dt_ = 0.02;
  double initial_v_yaw_ = 0.0;   // 前哨站转速先验 [rad/s]

  // 测量噪声参数
  double r_azimuth_ = 0.01;          // 方位角观测方差 rad^2，约 5.7 度
  double r_pitch_ = 0.003;           // 俯仰角观测方差 rad^2，约 3.1 度
  double r_distance_base_ = 0.0125;  // 距离观测方差系数，乘距离平方
  double r_yaw_base_ = 9e-2;
};

}  // namespace rm_auto_aim

#endif  // ARMOR_TRACKER__OUTPOST_TRACKER_HPP_
