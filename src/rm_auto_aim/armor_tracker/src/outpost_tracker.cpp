// 前哨站专用跟踪器。
//
// 目标几何：三块小装甲板绕同一根竖直轴旋转，半径相同，高度各不相同，圆心在
// 地面上的投影重合。水平面上看是个圆，竖直面上看是三个高度。
//
// 状态 10 维：圆心 x、vx、圆心 y、vy、基准高度、vz、旋转角、角速度、
// 板一高度差、板二高度差。板零的高度就是基准高度。
//
// 半径不放进状态里，直接用 kRadius 这个常数。单看一块板的时候半径根本不可观，
// 交给滤波去估只会越估越离谱，实测会一路塌到几毫米，圆心也跟着被拉偏。
// 半径本来是机械尺寸，写死更稳。
//
// 观测 4 维：方位角、俯仰角、斜距、板朝向角，和四板一致。

#include "armor_tracker/outpost_tracker.hpp"

#include <angles/angles.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/convert.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstddef>

#include <rclcpp/rclcpp.hpp>

namespace rm_auto_aim
{

namespace
{
// 状态维数，所有矩阵都按这个尺寸开
constexpr int kStateDim = 10;

// 转速方向投票用。攒够 30 帧板朝向，每隔 3 帧比一次转角。
// 单帧转角太小时不算数，跳变太大的当成解算锯齿丢掉。
// 攒 15 帧就够投票了。二十五赫兹下约半秒，转速一弧度每秒的话
// 隔三帧已有零点一二弧度的变化，远高于判定阈值，不需要等三十帧。
constexpr int kDirectionDataThresh = 15;
constexpr std::size_t kAngleCompareInterval = 3;
constexpr double kJumpThresh = 0.4;
constexpr double kStableThresh = 5e-3;

// 检测态允许连续丢多少帧才判丢。一帧就判丢的话，检测端抖一下就被打回 LOST，
// 然后重新初始化，整个跟踪一直在原地重启。设成 50 帧，二十多赫兹下差不多两秒，
// 足够扛过检测端常见的连续漏检。
// 丢帧阈值改成按时间。检测帧间隔实测二十五到五百毫秒不等，按帧数算没有意义。
// 阈值要比最坏帧间隔宽裕。实测最长断帧五百七十六毫秒，取八百毫秒，
// 断一两帧不至于降级。检测态给两秒，因为刚起步时观测本来就稀。
constexpr double kDetectLostTime = 1.0;   // 检测态丢这么久就回 LOST，保持快速重试
constexpr double kTrackLostTime = 3.0;    // 临时丢失超过这么久才彻底判丢，丢一两秒不重建

// 反推转速用的滑窗长度和合理性范围。十二帧在二十五赫兹下约半秒。
// 单帧 yaw 变化超过 0.3 弧度基本就是板号跳了 120 度，不能算进平均。
// 板号连读几次一致才认方向。两次就够，再多会拖慢判定。
constexpr int kDirectionVoteThresh = 2;

// 主动相位修正的系数和异常门限。系数是每帧吃掉多少比例的相位误差，
// 门限用来挡掉板号判错时那一百二十度的大跳。
constexpr double kPhaseFeedback = 0.0;  // 先关掉：实测会让转速虚高，见下
constexpr double kPhaseJumpThresh = 0.4;

constexpr std::size_t kYawHistoryLen = 12;
constexpr double kYawJumpThresh = 0.3;
constexpr double kMinSpinRate = 0.2;
constexpr double kMaxSpinRate = 5.0;

// 直角坐标转方位角、俯仰角、斜距
Eigen::Vector3d outpostXyzToYpd(const Eigen::Vector3d & xyz)
{
  const double x = xyz.x();                                 // 取 x
  const double y = xyz.y();                                 // 取 y
  const double z = xyz.z();                                 // 取 z
  const double xy_norm = std::max(std::hypot(x, y), 1e-6);  // 水平距离，防除零
  const double distance = std::max(xyz.norm(), 1e-6);       // 斜距，防除零
  return Eigen::Vector3d(std::atan2(y, x), std::atan2(z, xy_norm), distance);  // 方位、俯仰、斜距
}
}  // namespace

OutpostTracker::OutpostTracker(
  double max_match_distance, double max_match_yaw_diff, int tracking_thres, int lost_thres)
: target_state(Eigen::VectorXd::Zero(kStateDim)),  // 状态先清零
  max_match_distance_(max_match_distance),         // 认同一块板的距离门限
  max_match_yaw_diff_(max_match_yaw_diff),         // 板朝向的匹配门限
  tracking_thres_(tracking_thres),                 // 进跟踪要连续多少帧
  lost_thres_(lost_thres)                          // 丢多少帧算丢
{
}

void OutpostTracker::setProcessNoise(
  double sigma2_q_xyz, double sigma2_q_yaw, double dt, double initial_v_yaw)
{
  s2qxyz_ = sigma2_q_xyz;          // 位置的过程噪声
  s2qyaw_ = sigma2_q_yaw;          // 角度的过程噪声
  initial_v_yaw_ = initial_v_yaw;  // 转速先验
  if (dt > 1e-6) {                 // dt 有效才更新
    dt_ = dt;
  }
}

void OutpostTracker::init(const Armors::SharedPtr & armors_msg)
{
  if (armors_msg->armors.empty()) {  // 一帧里没板就没法初始化
    return;
  }

  // 挑离图像中心最近的一块，它最可能正对相机，解算也最准
  double min_distance = DBL_MAX;                 // 当前最小的偏距
  tracked_armor = armors_msg->armors.front();    // 先拿第一块兜底
  for (const auto & armor : armors_msg->armors) {  // 遍历本帧所有板
    if (armor.distance_to_image_center < min_distance) {  // 这块更靠中间
      min_distance = armor.distance_to_image_center;      // 更新最小偏距
      tracked_armor = armor;                              // 换成这块
    }
  }

  tracked_id = tracked_armor.number;   // 记下板号

  // 初始化不再喂朝向投票。检测端那个朝向优化转的是俯仰不是偏航，喂进去只会
  // 用噪声抢先锁一个错方向，而方向一旦非零，可靠的方位角投票就再也进不去。
  RCLCPP_INFO(
    rclcpp::get_logger("outpost_tracker"), "初始化，用板 %.2f 米处的观测",
    Eigen::Vector3d(
      tracked_armor.pose.position.x, tracked_armor.pose.position.y,
      tracked_armor.pose.position.z).norm());
  initEKF(tracked_armor);              // 用这块板起滤波
  tracker_state = Tracker::DETECTING;  // 先进检测态
  lost_time_ = 0.0;                    // 丢失计时清零，否则刚初始化就被旧时长判丢
  detect_count_ = 0;                   // 跨帧计数器全部清掉，别把上一段的状态带进来
  lost_count_ = 0;
  mismatch_count_ = 0;
  last_model_id = -1;
  last_az_valid_ = false;
}

void OutpostTracker::initEKF(const Armor & a)
{
  const double xa = a.pose.position.x;  // 板的 x
  const double ya = a.pose.position.y;  // 板的 y
  const double za = a.pose.position.z;  // 板的 z，也就是高度

  // yaw 不能直接用 PnP 解出来的板姿态。板正对相机时，板绕自身法线的旋转在几何上
  // 不可观测，解出来是噪声，实测在负八十七度到负三十五度之间乱跳。初值差五十度，
  // 云台按它算出的板位置也差五十度，转过头就看不见目标了。
  //
  // 但能完整看到的那块板一定在圆心靠近相机的一侧，所以拿板位置的方位角当初值。
  double yaw = std::atan2(ya, xa);  // 方位角当 yaw 初值
  last_yaw_ = yaw;                  // 记下最近一次的角度

  // 板落在圆周上，圆心就是板往外再推一个半径
  const double r = kRadius;            // 标称半径
  double xc = xa + r * std::cos(yaw);  // 圆心 x
  double yc = ya + r * std::sin(yaw);  // 圆心 y

  // 圆心物理上是钉死的。如果之前锁过一次，而且这个锁定值和眼前这块板还对得上，
  // 就沿用旧圆心，只按板相对圆心的方位角重解相位。板到圆心的水平距离本来应当
  // 等于半径，差得远说明锁定值是上一处场景留下来的，直接丢掉重算。
  // 之前这里没有校验，锁定值偏了四米之后还一直沿用，门限把所有观测都拒了，
  // 状态永久卡死。
  if (center_locked_) {
    const double d_locked = std::hypot(xa - locked_xc_, ya - locked_yc_);
    if (std::abs(d_locked - kRadius) > 0.6) {
      center_locked_ = false;
    }
  }
  if (center_locked_) {
    xc = locked_xc_;
    yc = locked_yc_;
    yaw = std::atan2(yc - ya, xc - xa);  // 这块板相对圆心的方位角就是它的相位
    last_yaw_ = yaw;
  }


  // 先当看到的是板零，另外两块用标称高度差。半径不进状态，上面算圆心时用的是常数
  target_state = Eigen::VectorXd::Zero(kStateDim);  // 先清空
  // 转速初值给零，代表暂时不知道转多快，交给滤波器从观测里学。
  // 注意零是待估初值，不是强制值，和以前那种每帧覆盖成常量完全是两回事。
  // 前哨站一直在转，所以预测必须跟着转，不能停在原地，否则板转到背面看不见的时候
  // 云台会对着一个不存在的静止相位一直打。
  const double spin = 0.0;
  const double za_state = za;  // 高度永远用实测，锁只管水平圆心
  // 两个高度差从零开始，交给滤波器从观测里学。看到的这块是 0 号板，它的高度
  // 就是基准高度，另外两块相对它的高度差一开始不知道，先当等高。
  target_state << xc, 0.0, yc, 0.0, za_state, 0.0, yaw, spin, 0.0, 0.0;  // 灌初值

  // 初始协方差。位置和高度给中等，速度必须给得很小。
  //
  // 之前速度那一项给了 10，标准差三米多每秒。前几帧观测一冲，滤波器就给圆心
  // 安上一个很大的速度，之后圆心按这个速度一路漂走，漂远了门限就拒掉所有观测，
  // 跟踪断掉重来，再漂一次。前哨站是固定在地上的，速度本来就该是零。
  Eigen::MatrixXd P0 = Eigen::MatrixXd::Identity(kStateDim, kStateDim);  // 先给单位阵
  P0.diagonal() << 0.04, 0.01, 0.04, 0.01,  // 圆心位置和速度
    0.04, 0.01,                              // 高度和速度
    0.25, 6.25,                              // 角度和角速度
    0.1, 0.1;                                // 两个高度差，留给观测去学

  // 从这里开始搭 10 维匀速模型。过程噪声的构造和四板一样，把加速度噪声按 dt
  // 展开到位置和速度上。早先这里用默认构造的 EKF，噪声矩阵压根没设，圆心估计
  // 抖得厉害，x 在两米一到四米七之间跳，云台拿着错的 yaw 追板，越追越偏。
  // 周期直接用成员 dt_，下面两个 lambda 里各自读一次

  auto 
  f = [this](const Eigen::VectorXd & x) -> Eigen::VectorXd {  // 状态转移
    // 必须读成员 dt_，不能按值捕获 dt。之前写成 [dt]，把构造时的 0.02 拷了进去，
    // 于是每帧都按 0.02 秒推进，而实际定时器间隔是 0.0135 秒，转速被放大 1.48 倍，
    // 实测 dyaw 恰好等于 v_yaw 乘 0.02。圆心也因此每帧超前，一直压不下去。
    const double dt = dt_;
      Eigen::VectorXd x_new = x;                 // 拷一份出来改
      x_new(0) += x(1) * dt;                     // 圆心 x 往前走
      x_new(2) += x(3) * dt;                     // 圆心 y 往前走
      x_new(4) += x(5) * dt;                     // 高度往前走
      x_new(6) = limitRad(x(6) + x(7) * dt);     // 角度往前走并归一
      return x_new;
    };

  auto j_f = [this](const Eigen::VectorXd &) -> Eigen::MatrixXd {  // 转移的雅可比
    const double dt = dt_;
      Eigen::MatrixXd F = Eigen::MatrixXd::Identity(kStateDim, kStateDim);  // 单位阵起步
      F(0, 1) = dt;                              // x 对 vx
      F(2, 3) = dt;                              // y 对 vy
      F(4, 5) = dt;                              // z 对 vz
      F(6, 7) = dt;                              // 角度对角速度
      return F;
    };

  // 观测函数这里是占位，真正用到时按板号在 updateOneArmor 里传
  auto h = [](const Eigen::VectorXd &) -> Eigen::VectorXd {
      return Eigen::VectorXd::Zero(4);           // 四维观测
    };
  auto j_h = [](const Eigen::VectorXd &) -> Eigen::MatrixXd {
      return Eigen::MatrixXd::Zero(4, kStateDim);  // 四乘十的占位
    };

  auto u_q = [this]() -> Eigen::MatrixXd {
      const double t = dt_;
      // 过程噪声按参考实现给。前哨站钉在地面上，圆心几乎不动，q_xy 给 0.01；
      // 高度比圆心更稳，q_z 给 0.001。之前圆心噪声给 0.5，滤波器会把观测残差
      // 用平移圆心去吃掉，相位反而不动，圆心自己带着全车跑。
      const double v1 = q_xy_;                   // 圆心噪声
      const double vz = q_z_;                    // 高度噪声
      const double v2 = s2qyaw_;                 // 角度噪声
      const double a = std::pow(t, 4) / 4.0;     // t 的四次项系数
      const double b = std::pow(t, 3) / 2.0;     // t 的三次项系数
      const double c = std::pow(t, 2);           // t 的二次项系数

      Eigen::MatrixXd q = Eigen::MatrixXd::Zero(kStateDim, kStateDim);  // 全零起步
      auto fill_cv_noise = [&](int pos, int vel, double var) {  // 给一个轴填噪声
        q(pos, pos) = a * var;                   // 位置方差
        q(pos, vel) = b * var;                   // 位置和速度的相关项
        q(vel, pos) = b * var;                   // 对称的那一项
        q(vel, vel) = c * var;                   // 速度方差
      };
      fill_cv_noise(0, 1, v1);  // 圆心 x 和 vx
      fill_cv_noise(2, 3, v1);  // 圆心 y 和 vy
      fill_cv_noise(4, 5, vz);  // 高度和 vz
      fill_cv_noise(6, 7, v2);  // 角度和角速度，和四板用同一套噪声
      q(8, 8) = a * q_dz_;      // 两个高度差按随机游走，慢慢跟观测
      q(9, 9) = a * q_dz_;
      // 这里原来有一行 q(7, 7) = 1e-6，把转速维几乎锁死，理由是当初估出来的转速
      // 只有真值的三成。那个结论是在检测端七成假观测、圆心冻在错误位置的时候得出的。
      // 现在观测干净了，圆心也准了，转速应当交回滤波器自己估。
      // 两个高度差是机械尺寸，当常量处理，噪声留零，只靠观测修正
      return q;
    };

  auto u_r = [](const Eigen::VectorXd &) -> Eigen::MatrixXd {
      return Eigen::MatrixXd::Identity(4, 4);    // 观测噪声在这里是占位
    };

  ekf_ = ExtendedKalmanFilter(f, h, j_f, j_h, u_q, u_r, P0);  // 建滤波器
  // 这里原来按板朝向算一个板号，再把相位平移过去。问题是检测端那个朝向优化
  // 转的是俯仰不是偏航，判出来的板号没有意义，相位平移之后高度又没有跟着平移，
  // 模型里三块板的标称高度整体错一档，观测全被门限拒掉。现在直接把看到的这块
  // 当成 0 号板，相位、圆心、高度都从同一块板推出来，初始状态自洽。
  // 板号的完整做法要等朝向修好之后再做，见第二批第三批。

  // 只有首次初始化才同步发布相位。丢锁重新捕获时相位保持不变，
  // 否则每次重新初始化都会让框跳一下，实测二十秒跳十三次，转速标准差零点八六。
  if (!initialized_) {
    pub_yaw_ = target_state[6];
  }
  ekf_.setState(target_state, P0);                            // 灌初值
  initialized_ = true;                                       // 模型函数和状态都齐了
}

void OutpostTracker::update(const Armors::SharedPtr & armors_msg)
{
  const Tracker::State prev_state = tracker_state;  // 记下迁移前的状态，方便打日志

  // 真实帧间隔。节点传进来的 dt 是写死的 0.02，实际跑起来是二十五赫兹左右，
  // 反推转速必须用真实间隔，不然后面差一倍。
  const double stamp = armors_msg->header.stamp.sec + armors_msg->header.stamp.nanosec * 1e-9;
  double raw_dt = 0.0;
  if (last_stamp_ > 0 && stamp > last_stamp_) {
    raw_dt = stamp - last_stamp_;
    if (raw_dt > 1e-3 && raw_dt < 0.5) frame_dt_ = raw_dt;
  }
  last_stamp_ = stamp;

  // 用实测帧间隔当 dt。节点传进来的那个是写死的 0.02 秒，而实际跑十二三赫兹，
  // 真实间隔六十多毫秒。不换的话每帧只按三分之一的时间推算旋转，转速算出来
  // 只有真值的三成，画面上就是框比真板转得慢一大截。
  dt_ = frame_dt_;

  // 预测已经搬到固定频率的定时器里做了，这里只负责融合这一帧观测。
  // 检测输出间隔中位三十八毫秒、尾部五百多毫秒，跟着检测节拍预测的话，
  // 框会停一下再猛冲一段，看起来就是转速时快时慢。

  // 丢帧时长按消息时间戳的真实间隔累加。帧间隔上限 0.5 秒只用来卡滤波的 dt，
  // 不能拿它算丢失时间，不然一次半秒的断帧只记成几十毫秒，三秒的超时会被拉长。
  lost_time_ += std::min(raw_dt, 1.0);

  bool matched = false;       // 本帧有没有匹配上
  int same_id_count = 0;      // 同号板的个数

  for (const auto & armor : armors_msg->armors) {  // 遍历本帧的板
    if (armor.number != tracked_id) {              // 板号不同就跳过
      continue;
    }
    same_id_count++;              // 同号板加一
    if (updateOneArmor(armor)) {  // 逐块融合
      matched = true;             // 标记匹配上了
      tracked_armor = armor;      // 记下这块板
    }
  }

  // 连续失配的软恢复。门限之外的观测不进滤波器，但连着几帧都对不上说明模型和
  // 实际已经错开了。这时候只把转速和方向清掉，圆心和相位全部保留，让方位角投票
  // 重新把方向找回来。和参考实现一样，不因为几帧对不上就把整个状态扔掉。
  // 连续失配先只记账，不做任何清理。实测清 spin_direction_ 会让 directionLocked
  // 变假，节点立刻停发目标，云台整块跳过；同时 propagate 把 v_yaw 压成零，
  // 相位冻住，门限只会拒得更狠。软恢复要等方向重投票机制做完再上。
  if (matched) {
    mismatch_count_ = 0;
  } else {
    ++mismatch_count_;
  }

  // 状态机
  switch (tracker_state) {
    case Tracker::DETECTING:  // 检测态
      if (matched) {
        lost_time_ = 0.0;                         // 有匹配就把丢失时长清掉
        if (++detect_count_ > tracking_thres_) {  // 连续够帧数了
          detect_count_ = 0;                      // 计数清零
          tracker_state = Tracker::TRACKING;      // 进跟踪
          lost_count_ = 0;                        // 丢失计数也清
        }
      } else {
        // 按时间判丢，不按帧数。帧间隔实测从二十五毫秒到五百多毫秒都有，
        // 二十帧可能是半秒也可能是十秒，按帧数算的阈值在时间上没有意义。
        if (lost_time_ > kDetectLostTime) {
          detect_count_ = 0;
          tracker_state = Tracker::LOST;          // 真的跟丢了
        }
      }
      break;
    case Tracker::TRACKING:  // 跟踪态
      if (!matched) {
        tracker_state = Tracker::TEMP_LOST;   // 一帧没跟上先降级，找回来立刻回跟踪
      } else {
        lost_time_ = 0.0;                     // 有板就清零
      }
      break;
    case Tracker::TEMP_LOST:  // 临时丢失
      if (matched) {
        lost_count_ = 0;
        lost_time_ = 0.0;                    // 不清的话恢复后一帧漏检又会超时
        tracker_state = Tracker::TRACKING;   // 找回来了
      } else if (lost_time_ > kTrackLostTime) {  // 再丢这么久就真没了
        tracker_state = Tracker::LOST;
      }
      break;
    case Tracker::LOST:
      // 丢锁之后不重建状态，靠新观测重新对齐。这里允许直接回到检测态，
      // 否则状态会一直停在 LOST，节点永远不会发布目标。
      if (matched) {
        tracker_state = Tracker::DETECTING;
        lost_time_ = 0.0;
      }
      break;
    default:
      break;
  }

  // 状态迁移打日志。跟踪老是断的时候，靠这个看是卡在检测态进不去，
  // 还是进了跟踪态又被丢帧打下来。
  if (prev_state != tracker_state) {
    auto name = [](Tracker::State s) {
        switch (s) {
          case Tracker::LOST: return "LOST";
          case Tracker::DETECTING: return "DETECTING";
          case Tracker::TRACKING: return "TRACKING";
          case Tracker::TEMP_LOST: return "TEMP_LOST";
        }
        return "?";
      };
    RCLCPP_INFO(
      rclcpp::get_logger("outpost_tracker"), "状态 %s -> %s  匹配=%d 已丢 %.2f 秒",
      name(prev_state), name(tracker_state), static_cast<int>(matched), lost_time_);
  }
}

bool OutpostTracker::updateOneArmor(const Armor & a)
{
  if (target_state.size() != kStateDim) {  // 没初始化就直接退出
    return false;
  }

  // 转向用实测板相对圆心的方位角变化来判。
  // 朝向那条路废弃了：实测每帧只变 0.015 弧度，和噪声同量级，投票结果每次启动都不同。
  // 方位角是位置量，板位置精度毫米级，圆心现在也准，信噪比高一个数量级。
  if (spin_direction_ == 0 && spin_sign_ == 0.0) {
    const double az = std::atan2(
      a.pose.position.y - target_state[2], a.pose.position.x - target_state[0]);
    if (last_az_valid_) {
      const double d = limitRad(az - last_az_pos_);
      if (std::abs(d) < 0.5) {  // 换板时跳一百二十度，滤掉
        if (d > 1e-3) {
          ++az_pos_;
        } else if (d < -1e-3) {
          ++az_neg_;
        }
        if (az_pos_ + az_neg_ >= 20) {
          // 板方位角增大对应模型里 yaw 增大，也就是正转
          spin_direction_ = (az_pos_ > az_neg_) ? 1 : -1;
          RCLCPP_INFO(
            rclcpp::get_logger("outpost_tracker"), "转向锁定为 %s  正%d 负%d",
            spin_direction_ > 0 ? "正" : "负", az_pos_, az_neg_);
          az_pos_ = 0;
          az_neg_ = 0;
        }
      }
    }
    last_az_pos_ = az;
    last_az_valid_ = true;
  }

  // 板号按位置判。三块板的候选位置在圆周上相隔一百二十度，弦长零点四八米，
  // 比门限和观测噪声都大得多，只要相位跟得住就能唯一确定。
  // 之前按高度判，高度又靠板号反推基准高度，两者互相污染，错一格就锁死，
  // 实测跑了六十秒基准高度漂到零点三二，中板高板有四成帧被标成零号一号。
  // 用位置判就没有这个循环：位置只依赖相位，相位只靠方位角观测。
  const int id = matchArmorIdByPos(a, target_state);

  // 用板号轮换顺序判转向。三块板高度不同，板号是唯一的，它按什么顺序换就说明了
  // 目标往哪边转。实测逆时针时是 0 变 2 变 1 变 0，也就是每次减一；反过来是加一。
  // 板朝向在正对相机时根本不可观测，所以方向不能从朝向拿。
  if (last_model_id >= 0 && id != last_model_id) {
    // 转速大小不再由换板间隔估计。规则里转速是固定值，估出来的值会抖：
    // 采样间隔零点八三秒一次、量化误差一帧就是百分之十、漏一次直接腰斩，
    // 而云台拿它算提前量，转速抖多少瞄准就偏多少。参考实现的做法是大小写死、
    // 只判方向，实测这是对的。这里只保留换板时刻的记账，供调试用。
    last_switch_stamp_ = last_stamp_;

    const int step = (id - last_model_id + kArmorsNum) % kArmorsNum;
    // 板号每次减一对应正号，每次加一对应负号。这个映射是实测定出来的：
    // 反过来之后 tracking 直接归零，说明在当前的模型和坐标约定下就是这样。
    const int dir = (step == kArmorsNum - 1) ? 1 : (step == 1 ? -1 : 0);
    if (dir != 0) {
      if (dir == direction_vote_) {
        ++direction_vote_count_;
      } else {
        direction_vote_ = dir;
        direction_vote_count_ = 1;
      }
      // 旧的轮换投票不再决定方向。方向只能由 updateTrackedId 里的六次换板锁定，
      // 两套逻辑并存时旧的先跑、把方向定成负的，新的锁定永远进不去，一直倒着转。
      (void)0;
    }
  }
  last_model_id = id;                            // 记下这次用的板号

  // 先做门限判断，不合格的观测直接扔掉，不要进滤波器。
  // 之前是先更新再回滚，等于让一个坏观测先在协方差里留下痕迹，几次下来圆心就被
  // 拖到错误的位置去了。前哨站的门限要比四板严得多，默认 0.1 米。
  const Eigen::Vector3d pred = hArmorXYZ(target_state, id);  // 按状态算出的板位置
  const Eigen::Vector3d meas(a.pose.position.x, a.pose.position.y, a.pose.position.z);  // 实测位置
  // 门限分两段。刚起步还在检测态时用宽门限，先把跟踪锁上；进入跟踪之后再收紧，
  // 防止假观测把已经锁好的状态拖走。全程用窄门限的话，检测端漏几帧就再也进不了
  // 跟踪态，一直在原地初始化。
  // 检测态和丢失态用宽门限，跟住之后收紧到 position_gate_。
  // 门限固定，不再按丢帧时间放大。实测残差中位零点四米，门限给小了大部分观测都
  // 进不来，状态一直得不到修正，反而会掉进重建循环。参考实现这里给的是零点八米，
  // 板号由高度保证，门限只负责挡掉离谱的观测。
  const double gate =
    (tracker_state == Tracker::DETECTING || tracker_state == Tracker::LOST)
      ? acquire_gate_
      : position_gate_;
  const double res = (pred - meas).norm();
  fprintf(
    stderr,
    "[vec] px=%.3f py=%.3f mx=%.3f my=%.3f cx=%.3f cy=%.3f pz=%.3f mz=%.3f id=%d za=%.3f\n",
    pred.x(), pred.y(), meas.x(), meas.y(), target_state[0], target_state[2],
    pred.z(), meas.z(), id, target_state[4]);
  if (res > gate) {
    return false;  // 差太远，这块板不是当前目标，或者距离解错了
  }

  const Eigen::Vector4d z = makeArmorYpdaMeasurement(a);  // 观测向量
  const Eigen::Matrix4d R = makeYpdaMeasurementNoiseR(    // 观测噪声
    Eigen::Vector3d(a.pose.position.x, a.pose.position.y, a.pose.position.z));
  const Eigen::MatrixXd H = hJacobian(target_state, id);  // 观测的雅可比

  auto h = [this, id](const Eigen::VectorXd & x) -> Eigen::VectorXd {
      return hArmorYPDA(x, id);  // 按板号预测观测
    };

  auto z_subtract = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
      Eigen::VectorXd c = a - b;  // 先求残差
      if (c.size() >= 4) {
        c[0] = limitRad(c[0]);    // 方位角归一
        c[1] = limitRad(c[1]);    // 俯仰角归一
        c[3] = limitRad(c[3]);    // 板朝向归一
      }
      return c;
    };

  const Eigen::VectorXd x_post = ekf_.update(z, H, R, h, z_subtract);  // 融合一次
  target_state = x_post;        // 接受这次更新
  last_yaw_ = target_state[6];  // 记下当前角度

  // 转速大小由参数给定，方向由板号轮换判出来。
  //
  // 为什么不交给滤波器估：三块板一百二十度对称，板号又能自由重选，滤波器只要换个
  // 板号就不用转 yaw。更根本的原因是相机永远只看得到正对镜头的那块板，它在 odom
  // 里几乎不动，整个旋转过程在观测上不存在。实测把强制值从一点零改成零点三，估出
  // 来的值就跟着从一点零变成零点三，完全放开则收敛到零点零九，等于没有信息。
  //
  // 大小按官方规则配，方向能判就判，判不出来先按正方向跑，别停在原地不动。
  if (spin_sign_ != 0.0) {
    spin_direction_ = (spin_sign_ > 0.0) ? 1 : -1;  // 手动覆盖，调试用
  }
  // 方向还没判出来时转速给零，不要猜。
  // 目标在二点五弧度每秒地转，方向猜错等于每帧都往反方向预测，一帧差零点二五弧度，
  // 四米外就是六十九毫米，几帧内必然超门限被拒，然后掉 LOST 重新初始化，永远锁不上。
  // 实测同一份代码一次 tracking 百分之九十三，一次百分之零，差别就在开局猜没猜对。
  // 给零的话预测停在原地，每帧靠观测修正，滞后只有几十毫米，能正常锁定，
  // 等板号换两次判出方向之后再按真实转速转。
  const double spin_mag = std::abs(initial_v_yaw_);  // 大小写死，只用参数
  static int spin_log = 0;
  if (++spin_log % 100 == 0) {
    RCLCPP_INFO(
      rclcpp::get_logger("outpost_tracker"), "转速参数 %.4f 方向 %+d 实际 %.4f",
      initial_v_yaw_, spin_direction_, spin_direction_ * spin_mag);
  }
  target_state[7] = (spin_direction_ == 0) ? 0.0 : spin_direction_ * spin_mag;

  // 两个高度差是状态量，不再每帧写回常数。限幅正负零点二五米，
  // 和参考实现一致，防止某次误观测把它拉飞。
  target_state[8] = std::clamp(target_state[8], -0.25, 0.25);
  target_state[9] = std::clamp(target_state[9], -0.25, 0.25);

  // 记住这次收敛到的圆心，丢锁重新捕获时沿用，避免圆心跳变
  locked_xc_ = target_state[0];
  locked_yc_ = target_state[2];
  locked_za_ = target_state[4];
  center_locked_ = true;


  // 主动相位修正。
  //
  // 只靠滤波更新的话，yaw 的修正量受卡尔曼增益限制，每帧只能拉一点，跟不上转速
  // 误差的累积，表现就是瞄着瞄着越来越偏。这里再用实测的板方位角和预测的板方位角
  // 做一次直接比对，按比例把相位拽过去。圆心和半径都已知，板的方位角就精确对应
  // 一个 yaw，这条修正是无偏的。
  //
  // 系数取小一点，单帧拉两成，几帧就把偏差吃掉了，又不会让框跟着测量噪声抖。
  const Eigen::Vector3d pred_after = hArmorXYZ(target_state, id);
  const double az_meas = std::atan2(meas.y() - target_state[2], meas.x() - target_state[0]);
  const double az_pred = std::atan2(pred_after.y() - target_state[2], pred_after.x() - target_state[0]);
  double phase_err = limitRad(az_meas - az_pred);
  if (std::abs(phase_err) > kPhaseJumpThresh) {
    phase_err = 0.0;  // 差得离谱多半是板号判错了，这次不修
  }
  target_state[6] += kPhaseFeedback * phase_err;

  ekf_.setState(target_state);
  return true;
}

void OutpostTracker::propagate(double dt)
{
  if (!initialized_ || target_state.size() != kStateDim) {
    return;  // 还没初始化，这时候调 predict 会因为模型函数没设而崩溃
  }
  if (dt > 1e-4 && dt < 0.5) {
    dt_ = dt;  // 用调用方给的真实时间步
  }
  const double yaw_before = target_state[6];
  target_state = ekf_.predict();
  static int pc = 0;
  if (++pc % 50 == 0) {
    fprintf(
      stderr, "[prop] dt=%.5f dyaw=%.5f vyaw=%.3f\n", dt_, limitRad(target_state[6] - yaw_before),
      target_state[7]);
  }

  // 和 update 里保持一致的三个强制项：转速大小、转速方向、两个高度差
  if (spin_sign_ != 0.0) {
    spin_direction_ = (spin_sign_ > 0.0) ? 1 : -1;
  }
  // 转速大小取参数，方向优先用板号轮换判出来的结果，判不出来先按正方向跑。
  // 不转是不行的：目标一直在转，转速给零等于预测一个静止的假目标。
  // 判出来之后会被下面的赋值覆盖，所以先给个默认值不会锁死。
  // 方向还没判出来时转速给零，不要猜。
  // 目标在二点五弧度每秒地转，方向猜错等于每帧都往反方向预测，一帧差零点二五弧度，
  // 四米外就是六十九毫米，几帧内必然超门限被拒，然后掉 LOST 重新初始化，永远锁不上。
  // 实测同一份代码一次 tracking 百分之九十三，一次百分之零，差别就在开局猜没猜对。
  // 给零的话预测停在原地，每帧靠观测修正，滞后只有几十毫米，能正常锁定，
  // 等板号换两次判出方向之后再按真实转速转。
  const double spin_mag = std::abs(initial_v_yaw_);  // 大小写死，只用参数
  target_state[7] = (spin_direction_ == 0) ? 0.0 : spin_direction_ * spin_mag;
  target_state[8] = std::clamp(target_state[8], -0.25, 0.25);
  target_state[9] = std::clamp(target_state[9], -0.25, 0.25);
  ekf_.setState(target_state);

  pub_yaw_ = target_state[6];  // 发布相位就是滤波器相位，只有一处积分

  // 发布相位直接取滤波器状态，不再自己积分。
  // 之前在这里又积分了一次，和滤波器 predict 里的推进叠加，实测转速跑到四点半，
  // 是命令值二点五一三的将近两倍，圆心也被拖着偏。yaw 只能有一个积分环节。
}

void OutpostTracker::updateSpinFromYaw(double plate_azimuth)
{
  yaw_history_.push_back(plate_azimuth);  // 收一帧实测方位角
  if (yaw_history_.size() > kYawHistoryLen) {
    yaw_history_.erase(yaw_history_.begin());  // 滑窗
  }
  if (yaw_history_.size() < kYawHistoryLen) {
    return;  // 窗口还没填满
  }

  double sum = 0.0;
  int valid = 0;
  for (std::size_t i = 1; i < yaw_history_.size(); ++i) {
    const double diff = limitRad(yaw_history_[i] - yaw_history_[i - 1]);  // 解缠
    if (std::abs(diff) > kYawJumpThresh) {
      continue;  // 板号跳变，丢掉这个样本
    }
    sum += diff;
    ++valid;
  }
  if (valid < static_cast<int>(kYawHistoryLen) / 2) {
    return;  // 有效样本太少，这次不更新
  }

  const double rate = sum / valid / frame_dt_;  // 平均每帧变化除以帧间隔
  if (!std::isfinite(rate) || std::abs(rate) < kMinSpinRate || std::abs(rate) > kMaxSpinRate) {
    return;  // 不在合理范围，多半是观测在跳
  }

  // 一阶平滑。单帧估计有噪声，直接用会让框抖；平滑之后场上改转速也能在半秒内跟上。
  if (estimated_spin_valid_) {
    estimated_spin_ = 0.7 * estimated_spin_ + 0.3 * rate;
  } else {
    estimated_spin_ = rate;
    estimated_spin_valid_ = true;
  }
  spin_direction_ = (estimated_spin_ >= 0.0) ? 1 : -1;  // 符号一起估出来
}

void OutpostTracker::calDirection(double orient_yaw)
{
  // 方向一旦判出来就不再改，避免来回横跳
  if (spin_direction_ != 0) {
    return;
  }
  direction_data_.push_back(orient_yaw);  // 攒这一帧的板朝向
  if (static_cast<int>(direction_data_.size()) < kDirectionDataThresh) {
    return;  // 数据还不够，先不投票
  }

  int anticlockwise = 0, clockwise = 0, stable = 0, jump = 0;
  for (std::size_t i = kAngleCompareInterval; i < direction_data_.size(); ++i) {
    // 隔几帧比一次，能放大转角，抗单帧噪声
    const double diff =
      limitRad(direction_data_[i] - direction_data_[i - kAngleCompareInterval]);
    if (std::abs(diff) > kJumpThresh) {
      ++jump;  // 跳变太大，当成解算锯齿丢掉
      continue;
    }
    if (diff > kStableThresh) {
      ++anticlockwise;
    } else if (diff < -kStableThresh) {
      ++clockwise;
    } else {
      ++stable;
    }
  }

  // 票数最多的那个方向胜出。这里要求领先得足够明显，不然就再攒一轮。
  // 判反了代价很大，宁可多等几帧。
  const int majority = std::max({anticlockwise, clockwise, stable});
  if (majority >= static_cast<int>(direction_data_.size()) * 2 / 3) {
    if (majority == anticlockwise) {
      spin_direction_ = 1;
    } else if (majority == clockwise) {
      spin_direction_ = -1;
    } else {
      spin_direction_ = 0;  // 一直不动，判不出来
    }
  } else {
    spin_direction_ = 0;  // 票数分散，再攒一轮
  }
  if (spin_direction_ != 0) {
    RCLCPP_INFO(
      rclcpp::get_logger("outpost_tracker"), "前哨站转向判为 %s",
      spin_direction_ > 0 ? "逆时针" : "顺时针");
  }
  direction_data_.clear();  // 这一轮数据用完清掉
}

void OutpostTracker::voteSpinDirection(double orient_yaw)
{
  if (spin_direction_ != 0) {
    return;  // 方向已经定了
  }
  dir_data_.push_back(orient_yaw);
  if (static_cast<int>(dir_data_.size()) < kDirectionVoteThresh * 10) {
    return;  // 数据不够，阈值是三十帧
  }

  constexpr std::size_t kInterval = 3;    // 隔三帧比一次
  constexpr double kStableAngle = 5e-3;   // 小于这个算没动
  constexpr double kJumpAngle = 0.4;      // 大于这个算折返或误判，丢掉
  int anti = 0, cw = 0, stable = 0;
  for (std::size_t i = kInterval; i < dir_data_.size(); ++i) {
    const double d = limitRad(dir_data_[i] - dir_data_[i - kInterval]);
    if (std::abs(d) > kJumpAngle) {
      continue;
    }
    if (d > kStableAngle) {
      ++anti;
    } else if (d < -kStableAngle) {
      ++cw;
    } else {
      ++stable;
    }
  }

  // 朝向增大对我们模型来说对应 yaw 减小，所以符号要翻。
  // 参考实现的注释是"角度增大等于逆时针"，那是在他们的相机和坐标约定下；
  // 我们模型里板位置是 圆心 减 半径乘方向，yaw 增大时板方位角增大，
  // 而实测朝向是减小的，两者差一个符号。这一处是标定，不是猜。
  if (anti > cw && anti > stable) {
    spin_direction_ = -1;
  } else if (cw > anti && cw > stable) {
    spin_direction_ = 1;
  }
  dir_data_.clear();
  if (spin_direction_ != 0) {
    RCLCPP_INFO(
      rclcpp::get_logger("outpost_tracker"), "转向锁定为 %s 票数 正%d 负%d 不动%d",
      spin_direction_ > 0 ? "正" : "负", anti, cw, stable);
  }
}

int OutpostTracker::matchArmorIdByOrient(const Armor & a, const Eigen::VectorXd & x) const
{
  const double obs = getRawYaw(a.pose.orientation);
  // 实测朝向和模型里第 i 块板朝向之间可能差半圈，取决于 PnP 与模型各自的方向约定，
  // 两种偏移都试一遍，取全局残差最小的那个组合。
  // 偏移量标定过：不加减半圈时残差中位二十五点九度，加半圈是三十四点一度，
  // 前者更优并且在六成五的帧上胜出，所以固定不用偏移。
  // 每帧两种都试再取小的那个是不对的，会选到残差小但位置错的那个假设。
  int best_id = 0;
  double best_err = DBL_MAX;
  double best_signed = 0.0;
  for (int i = 0; i < kArmorsNum; ++i) {
    const double pred = x[6] + i * 2.0 * M_PI / kArmorsNum;
    const double signed_err = limitRad(obs - pred);
    const double err = std::abs(signed_err);
    if (err < best_err) {
      best_err = err;
      best_signed = signed_err;
      best_id = i;
    }
  }
  fprintf(stderr, "[phase] err=%+.1f id=%d\n", best_signed * 57.3, best_id);
  // 板号连续性约束。三块板间隔一百二十度，从当前这块跳到隔两格的下一块，
  // 物理上要一秒以上，而检测帧间隔只有几十毫秒，正常不可能发生。
  // 出现就是高度误判，一次误判会把圆心甩出半米，这就是"圆心完全错"的来源。
  if (last_id_ >= 0 && (best_id - last_id_ + kArmorsNum) % kArmorsNum == 2) {
    return last_id_;
  }
  last_id_ = best_id;
  return best_id;
}

int OutpostTracker::updateTrackedId(double z_meas, double az_meas)
{
  constexpr double kHandoverJump = 0.055;  // 半个板间距，超过说明换板了
  constexpr int kAnchorSamples = 40;       // 每个板号攒够多少样本做一次顺序校验

  // 还没锚定：只这一次用绝对高度找最接近的板号，之后全靠增量
  if (tracked_id_est_ < 0) {
    const double za = target_state[4];
    const double dz[3] = {0.0, kH1, kH2};
    int best = 0;
    double bd = DBL_MAX;
    for (int i = 0; i < kArmorsNum; ++i) {
      const double d = std::abs(za + dz[i] - z_meas);
      if (d < bd) { bd = d; best = i; }
    }
    tracked_id_est_ = best;
    last_meas_z_ = z_meas;
    return best;
  }

  // 换板检测只看相邻帧的高度跳变，不看绝对值。底盘高度变了、odom 漂了，
  // 跳变幅度不变，所以这个判据在哪台车上都成立。
  if (std::abs(z_meas - last_meas_z_) > kHandoverJump) {
    // 记下这次换板时看到的高度，用来定转向
    if (handover_count_ < 8) {
      handover_z_[handover_count_] = z_meas;
    }
    ++handover_count_;

    // 转向由方位角差判。一块板可见的那段时间里它沿圆周扫过一百二十度，
    // 所以换板瞬间新板和旧板的方位角差接近正负一百二十度，符号就是转向。
    // 高度序列那个判法废弃了：只比第一次和第三次换板，样本一误检符号就翻，
    // 而且一锁整局，实测同一台仿真器两次能判出相反的结论。
    if (spin_direction_ == 0 && handover_count_ >= 2) {
      const double delta = limitRad(az_meas - last_az_);
      if (std::abs(delta) > 1.5) {  // 接近一百二十度才算有效
        const int v = (delta > 0.0) ? 1 : -1;
        if (v == az_vote_) {
          ++az_vote_count_;
        } else {
          az_vote_ = v;
          az_vote_count_ = 1;
        }
        if (az_vote_count_ >= 3) {  // 三次同向才定案
          spin_direction_ = az_vote_;
          tracked_id_est_ = -1;
          RCLCPP_INFO(
            rclcpp::get_logger("outpost_tracker"), "转向锁定为 %s",
            spin_direction_ > 0 ? "正" : "负");
        }
      }
    }

    const int dir = (spin_direction_ != 0) ? spin_direction_ : 1;
    tracked_id_est_ = (tracked_id_est_ + dir + kArmorsNum) % kArmorsNum;
  }
  last_meas_z_ = z_meas;
  last_az_ = az_meas;

  // 慢速校验：每个板号累计高度均值，三者的高低顺序必须和板号一致。
  // 顺序是相对关系，机器人跑到哪、odom 怎么漂都不影响，所以用它当锚最可靠。
  id_z_sum_[tracked_id_est_] += z_meas;
  ++id_z_cnt_[tracked_id_est_];
  if (id_z_cnt_[0] >= kAnchorSamples && id_z_cnt_[1] >= kAnchorSamples &&
    id_z_cnt_[2] >= kAnchorSamples)
  {
    const double m0 = id_z_sum_[0] / id_z_cnt_[0];
    const double m1 = id_z_sum_[1] / id_z_cnt_[1];
    const double m2 = id_z_sum_[2] / id_z_cnt_[2];
    if (!(m0 < m1 && m1 < m2)) {
      // 顺序不对，说明锚偏了。按实测高低重排板号。
      fprintf(stderr, "[idfix] 高度顺序不对 %.3f %.3f %.3f 重新锚定\n", m0, m1, m2);
      tracked_id_est_ = -1;  // 下一帧用绝对高度重锚一次
      for (int i = 0; i < kArmorsNum; ++i) { id_z_sum_[i] = 0.0; id_z_cnt_[i] = 0; }
    }
  }
  return tracked_id_est_;
}

int OutpostTracker::matchArmorIdByPos(const Armor & a, const Eigen::VectorXd & x) const
{
  // 只看水平面。三块板的候选位置在圆周上相隔一百二十度，弦长零点四八米，
  // 远比高度差零点一零二米好分。高度交给状态去学，不参与板号。
  const double mx = a.pose.position.x;
  const double my = a.pose.position.y;
  int best = 0;
  double best_d = DBL_MAX;
  for (int i = 0; i < kArmorsNum; ++i) {
    const Eigen::Vector3d p = hArmorXYZ(x, i);
    const double d = std::hypot(p.x() - mx, p.y() - my);
    if (d < best_d) {
      best_d = d;
      best = i;
    }
  }
  return best;
}

int OutpostTracker::matchArmorId(const Armor & a, const Eigen::VectorXd & x) const
{
  // 判板号只能看高度，不能看位置。三块板规格一模一样，任一时刻基本只看得到一块，
  // 按位置去对会有 120 度的三重歧义，同一块板既能算零号也能算一号，yaw 就没约束了。
  // 四板靠 armor.type 就能定板号，前哨站没这个条件，高度是最好用的抓手。
  //
  // 试过改用板朝向判板号，效果更差。解出来的朝向噪声太大，板号在相邻两块之间来回
  // 跳，每跳一次 yaw 差 120 度，跟踪状态被反复打断，tracking 从百分百掉到一半。
  const double az = a.pose.position.z;                  // 实测高度
  const double za = x[4];                               // 估计的基准高度
  const double z_of_id[3] = {za, za + x[8], za + x[9]};  // 三块板各自的理论高度

  int best_id = 0;           // 先当零号
  double best_dz = DBL_MAX;  // 当前最小的高度差
  for (int id = 0; id < kArmorsNum; ++id) {         // 三块挨个比
    const double d = std::abs(z_of_id[id] - az);    // 高度差
    if (d < best_dz) {                              // 更接近
      best_dz = d;
      best_id = id;                                 // 记下这块
    }
  }
  return best_id;  // 返回最像的那块
}

Eigen::Vector3d OutpostTracker::hArmorXYZ(const Eigen::VectorXd & x, int id) const
{
  const double angle = limitRad(x[6] + id * 2.0 * M_PI / static_cast<double>(kArmorsNum));  // 这块板的角
  const double r = kRadius;                                                                // 半径是常数
  // 板号决定高度，零号用基准，一号二号再加差值
  const double h = (id == 1) ? x[8] : ((id == 2) ? x[9] : 0.0);  // 高度偏移

  const double armor_x = x[0] - r * std::cos(angle);  // 板的 x
  const double armor_y = x[2] - r * std::sin(angle);  // 板的 y
  const double armor_z = x[4] + h;                    // 板的 z
  return Eigen::Vector3d(armor_x, armor_y, armor_z);  // 拼成位置
}

Eigen::Vector4d OutpostTracker::hArmorYPDA(const Eigen::VectorXd & x, int id) const
{
  const Eigen::Vector3d xyz = hArmorXYZ(x, id);       // 先算位置
  const Eigen::Vector3d ypd = outpostXyzToYpd(xyz);   // 转成方位俯仰斜距
  const double angle = limitRad(x[6] + id * 2.0 * M_PI / static_cast<double>(kArmorsNum));  // 板的角度
  return Eigen::Vector4d(ypd[0], ypd[1], ypd[2], angle);  // 拼成四维观测
}

Eigen::MatrixXd OutpostTracker::hJacobian(const Eigen::VectorXd & x, int id) const
{
  // 数值差分求雅可比，结构简单也不容易推错
  constexpr double kEps = 1e-6;                             // 差分步长
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(4, kStateDim);  // 四乘十一
  for (int i = 0; i < kStateDim; ++i) {                     // 每一维挨个求
    Eigen::VectorXd xp = x;                                 // 正扰动的副本
    Eigen::VectorXd xm = x;                                 // 负扰动的副本
    xp[i] += kEps;
    xm[i] -= kEps;
    H.col(i) = (hArmorYPDA(xp, id) - hArmorYPDA(xm, id)) / (2.0 * kEps);  // 中心差分
  }
  return H;
}

Eigen::Vector4d OutpostTracker::makeArmorYpdaMeasurement(const Armor & a) const
{
  const Eigen::Vector3d xyz(a.pose.position.x, a.pose.position.y, a.pose.position.z);  // 实测位置
  const Eigen::Vector3d ypd = outpostXyzToYpd(xyz);                                   // 转成角度
  return Eigen::Vector4d(ypd[0], ypd[1], ypd[2], getRawYaw(a.pose.orientation));      // 带上板朝向
}

Eigen::Matrix4d OutpostTracker::makeYpdaMeasurementNoiseR(const Eigen::Vector3d & armor_xyz) const
{
  // 观测是方位、俯仰、斜距、板朝向。方位和俯仰的误差来自像素，折算成角度和距离
  // 无关，所以给常数。距离的误差和距离平方成正比，板越斜误差越大，用斜角再放大一点。
  // 之前三个量都乘了距离平方，方位噪声在四米处到了十四度，距离噪声到了四米，
  // 等于把观测全部放空，滤波器只能自由飞。四板那边同样是常数加对数缩放。
  const double distance = std::max(armor_xyz.norm(), 1e-3);  // 斜距
  const double az_meas = std::atan2(armor_xyz.y(), armor_xyz.x());      // 实测方位
  const double az_center = std::atan2(target_state[2], target_state[0]);  // 圆心方位
  double skew = az_meas - az_center;                         // 板偏离视线的角度
  while (skew > M_PI) {
    skew -= 2.0 * M_PI;
  }
  while (skew < -M_PI) {
    skew += 2.0 * M_PI;
  }
  Eigen::Matrix4d R = Eigen::Matrix4d::Zero();               // 先清零
  R(0, 0) = r_azimuth_;                                      // 方位角噪声
  R(1, 1) = r_pitch_;                                        // 俯仰角噪声
  R(2, 2) = r_distance_base_ * distance * distance * (skew * skew + 1.0);  // 斜距噪声
  // 第四维是解算出来的板朝向，现在还不能信，方差放到极大，等第二批把检测端的
  // 偏航优化修好之后再打开。
  R(3, 3) = 1e6;
  return R;
}

void OutpostTracker::fillTargetMsg(Target & msg) const
{
  msg.tracking = (tracker_state == Tracker::TRACKING ||  // 正在跟踪
                  tracker_state == Tracker::TEMP_LOST);   // 或者刚丢一下，都算在跟
  msg.id = tracked_id;                                    // 板号
  msg.armors_num = kArmorsNum;                            // 三块板

  if (target_state.size() == kStateDim) {  // 有状态才填
    msg.position.x = target_state[0];      // 圆心 x
    msg.position.y = target_state[2];      // 圆心 y
    msg.position.z = target_state[4];      // 基准高度
    msg.velocity.x = target_state[1];      // 速度 x
    msg.velocity.y = target_state[3];      // 速度 y
    msg.velocity.z = target_state[5];      // 速度 z
msg.yaw = pub_yaw_;  // 平滑后的相位             // 旋转角
    msg.v_yaw = target_state[7];           // 角速度
    msg.radius_1 = kRadius;                // 半径是常数，不做估计
    msg.radius_2 = kRadius;                // 三块板半径相同
    msg.dz = 0.0;                          // 前哨站没有高低两组的说法
    // 三块板的高度各不相同，只靠上面那个标量 dz 表达不了，这里逐板给出来。
    // 板零用基准高度，板一和板二是加在基准上的差值。
    msg.dz_list = {0.0, target_state[8], target_state[9]};
  }
}

double OutpostTracker::limitRad(double angle)
{
  while (angle > M_PI) {      // 超过 π 就往下减
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {     // 小于负 π 就往上加
    angle += 2.0 * M_PI;
  }
  return angle;
}

double OutpostTracker::getRawYaw(const geometry_msgs::msg::Quaternion & q)
{
  tf2::Quaternion tf_q;       // tf2 的四元数
  tf2::fromMsg(q, tf_q);      // 从消息转过来
  double roll = 0.0;          // 横滚只用占位
  double pitch = 0.0;         // 俯仰只用占位
  double yaw = 0.0;           // 真正要的偏航
  tf2::Matrix3x3(tf_q).getRPY(roll, pitch, yaw);  // 转成欧拉角
  return yaw;
}

}  // namespace rm_auto_aim
