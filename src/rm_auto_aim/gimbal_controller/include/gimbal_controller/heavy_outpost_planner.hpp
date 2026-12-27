// 重装机器人（42mm 大弹丸、重云台）前哨站吊射规划器（纯算法，无 ROS 依赖）。
//
// 设计目标（对应与组长讨论的思路）：
//   1. 云台不追板。云台预先驻留在一个固定方向（fixed 纯站桩），或者只在每块板到达前的
//      空窗期把俯仰步进到下一块板的高度档（pitch_step），用“时间提前量”替代“云台角度提前量”。
//   2. 重云台响应慢不再致命：只有云台真实角度进入预瞄容差并驻留足够时间后才允许开火。
//      提前量只包含“发射延迟 + 子弹飞行时间”（约 0.2~0.3s），不包含云台转动时间。
//   3. 42mm 弹丸初速低（规则上限 16.5 m/s）、下坠大，必须做完整抛物线/带阻力弹道解算，
//      并且从“枪口”位置起算（模拟器枪口在 pitch 轴沿炮管方向前 0.48m）。
//   4. 42mm 每发加 100 热量（上限 300，冷却 100/s）且弹量珍贵，默认使用脉冲点射 +
//      滑动热量保护，绝不按住扳机泼水。
//   5. 全程使用标准数学坐标（odom 系，原点在 pitch 轴）：
//      yaw 绕 +Z 逆时针为正（atan2(y, x)），pitch 抬头为正（rad），长度单位 m，时间单位 s。
//
// 本文件只在 outpost_heavy_mode=true 时被云台节点调用，不影响现有任何自瞄逻辑。

#ifndef GIMBAL_CONTROLLER__HEAVY_OUTPOST_PLANNER_HPP_
#define GIMBAL_CONTROLLER__HEAVY_OUTPOST_PLANNER_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

namespace rm_auto_aim
{
namespace heavy
{

constexpr double kPi = 3.14159265358979323846;

inline double wrapPi(double a)
{
  while (a > kPi) a -= 2.0 * kPi;
  while (a < -kPi) a += 2.0 * kPi;
  return a;
}

inline double shortestAngularDistance(double from, double to)
{
  return wrapPi(to - from);
}

inline double deg2rad(double deg) { return deg * kPi / 180.0; }

struct BallisticParams
{
  double v0 = 16.5;                // 弹丸出膛初速 m/s（2027 规则 42mm 上限 16.5）
  double g = 9.81;                 // 重力加速度 m/s^2
  double muzzle_forward = 0.48;    // 枪口相对 pitch 轴沿炮管方向前伸 m
  double muzzle_up = 0.0;          // 枪口相对 pitch 轴沿炮管上法线的偏移 m（模拟器为 0）
  double drag_cd = 0.0;            // 空气阻力系数（模拟器为真空无风阻=0；实车可标定）
  double air_density = 1.2;        // 空气密度 kg/m^3
  double projectile_mass = 0.0445; // 42mm 弹丸质量 kg（规则 44.5g）
  double projectile_radius = 0.02125;  // 42mm 弹丸半径 m（规则直径 42.5mm）
  double pitch_min = -0.35;        // 低抛搜索下限 rad
  double pitch_max = 0.55;         // 低抛搜索上限 rad（远低于高抛支，保证单调解唯一）
};

struct BallisticSolution
{
  bool valid = false;
  double pitch = 0.0;      // 发射俯仰角 rad（抬头为正）
  double fly_time = 0.0;   // 弹丸从枪口飞到目标水平射程的时间 s
};

// 大弹丸弹道解算器
class HeavyBallistics
{
public:
  explicit HeavyBallistics(const BallisticParams & p = BallisticParams()) : p_(p) {}

  void setParams(const BallisticParams & p) { p_ = p; }
  const BallisticParams & params() const { return p_; }

  // 给定发射俯仰角 pitch 与方位角 yaw，求弹丸飞到水平射程 S 时的高度和飞行时间。
  // S 是从 pitch 轴沿水平方向 (cos yaw, sin yaw) 度量的距离。
  bool trajectoryAtRange(double pitch, double yaw, double S, double & out_z, double & out_tof) const
  {
    if (!(S > 0.0) || !std::isfinite(S)) return false;
    const double v0 = p_.v0;
    if (!(v0 > 1.0)) return false;
    const double cp = std::cos(pitch);
    const double sp = std::sin(pitch);
    if (std::abs(cp) < 1e-3) return false;

    // 炮管方向单位向量 d 与炮管平面内上法线单位向量 u
    const double dx = cp * std::cos(yaw), dy = cp * std::sin(yaw), dz = sp;
    const double ux = -sp * std::cos(yaw), uy = -sp * std::sin(yaw), uz = cp;

    // 枪口初始位置 M = muzzle_forward * d + muzzle_up * u（相对 pitch 轴）
    const double mx = p_.muzzle_forward * dx + p_.muzzle_up * ux;
    const double my = p_.muzzle_forward * dy + p_.muzzle_up * uy;
    const double mz = p_.muzzle_forward * dz + p_.muzzle_up * uz;
    const double s_m = mx * std::cos(yaw) + my * std::sin(yaw);  // 枪口沿发射方向的水平投影

    const double k_drag =
      0.5 * p_.air_density * p_.drag_cd * kPi * p_.projectile_radius * p_.projectile_radius /
      std::max(p_.projectile_mass, 1e-6);

    if (k_drag < 1e-9) {
      // 真空闭式解：水平匀速、竖直自由落体，O(1) 精确
      const double vh = v0 * cp;
      if (vh <= 1e-6) return false;
      const double t = (S - s_m) / vh;
      if (t <= 0.0 || t > 5.0 || !std::isfinite(t)) return false;
      out_tof = t;
      out_z = mz + v0 * sp * t - 0.5 * p_.g * t * t;
      return std::isfinite(out_z);
    }

    // 有风阻：RK4 积分到射程 S，并在跨点一步内线性插值，消除步长量化误差
    double x = mx, y = my, z = mz;
    double vx = v0 * dx, vy = v0 * dy, vz = v0 * dz;
    double t = 0.0;
    constexpr double dt = 0.001;
    for (int step = 0; step < 5000 && t < 5.0; ++step) {
      const double prev_s = x * std::cos(yaw) + y * std::sin(yaw);
      const double prev_z = z;
      const double prev_t = t;

      double nx = x, ny = y, nz = z, nvx = vx, nvy = vy, nvz = vz;
      rk4Step(nx, ny, nz, nvx, nvy, nvz, dt, k_drag);
      t += dt;
      const double cur_s = nx * std::cos(yaw) + ny * std::sin(yaw);

      if (cur_s >= S) {
        const double denom = cur_s - prev_s;
        const double ratio = std::abs(denom) > 1e-12 ? (S - prev_s) / denom : 1.0;
        out_tof = prev_t + ratio * (t - prev_t);
        out_z = prev_z + ratio * (nz - prev_z);
        return std::isfinite(out_z);
      }
      x = nx; y = ny; z = nz;
      vx = nvx; vy = nvy; vz = nvz;
    }
    return false;
  }

  // 解低抛支俯仰角与飞行时间：永远取最低（飞行时间最短）的那个根，绝不误选高抛支。
  BallisticSolution solveLowArc(double yaw, double tx, double ty, double tz) const
  {
    BallisticSolution out;
    const double S = tx * std::cos(yaw) + ty * std::sin(yaw);
    if (!(S > p_.muzzle_forward + 0.05) || !std::isfinite(S)) return out;

    const double lo_bound = p_.pitch_min;
    const double hi_bound = std::min(p_.pitch_max, 0.78);  // 严格处于最大射程角以下的单调区

    auto f = [&](double pitch, double & tof) -> double {
      double z = 0.0, t = 0.0;
      if (!trajectoryAtRange(pitch, yaw, S, z, t)) {
        tof = 0.0;
        return -1e6;
      }
      tof = t;
      return z - tz;
    };

    double bracket_lo = lo_bound, bracket_hi = hi_bound;
    bool found = false;
    {
      double t0 = 0.0;
      const double f0 = f(lo_bound, t0);
      if (f0 >= 0.0) {
        out.pitch = lo_bound;
        out.fly_time = t0;
        out.valid = (t0 > 0.0);
        return out;
      }
      constexpr double coarse_step = 0.01;  // 0.57° 粗扫，第一个变号区间就是最低根
      double prev_p = lo_bound, prev_f = f0;
      for (double p = lo_bound + coarse_step; p <= hi_bound + 1e-9; p += coarse_step) {
        const double pc = std::min(p, hi_bound);
        double tof_c = 0.0;
        const double fc = f(pc, tof_c);
        if (prev_f < 0.0 && fc >= 0.0) {
          bracket_lo = prev_p;
          bracket_hi = pc;
          found = true;
          break;
        }
        prev_p = pc;
        prev_f = fc;
        if (pc >= hi_bound) break;
      }
    }

    if (!found) {
      out.pitch = hi_bound;
      double tof_h = 0.0;
      f(hi_bound, tof_h);
      out.fly_time = tof_h > 0.0 ? tof_h : (S / p_.v0);
      out.valid = false;
      return out;
    }

    double tof_mid = 0.0;
    double mid = 0.5 * (bracket_lo + bracket_hi);
    for (int iter = 0; iter < 24; ++iter) {
      mid = 0.5 * (bracket_lo + bracket_hi);
      const double fm = f(mid, tof_mid);
      if (std::abs(fm) < 1e-4) break;  // 高度误差 < 0.1 mm
      if (fm < 0.0) bracket_lo = mid;
      else bracket_hi = mid;
    }
    f(mid, tof_mid);
    out.pitch = mid;
    out.fly_time = tof_mid > 0.0 ? tof_mid : (S / p_.v0);
    out.valid = std::isfinite(mid) && std::isfinite(out.fly_time);
    return out;
  }

private:
  BallisticParams p_;

  void accel(double vx, double vy, double vz, double k_drag,
             double & ax, double & ay, double & az) const
  {
    const double v = std::sqrt(vx * vx + vy * vy + vz * vz);
    ax = -k_drag * v * vx;
    ay = -k_drag * v * vy;
    az = -k_drag * v * vz - p_.g;
  }

  // 标准四阶龙格库塔：状态为 (x,y,z,vx,vy,vz)，导数为 (vx,vy,vz,ax,ay,az)
  void rk4Step(double & x, double & y, double & z,
               double & vx, double & vy, double & vz,
               double dt, double k_drag) const
  {
    double ax1, ay1, az1, ax2, ay2, az2, ax3, ay3, az3, ax4, ay4, az4;
    accel(vx, vy, vz, k_drag, ax1, ay1, az1);

    accel(vx + 0.5 * dt * ax1, vy + 0.5 * dt * ay1, vz + 0.5 * dt * az1,
          k_drag, ax2, ay2, az2);
    accel(vx + 0.5 * dt * ax2, vy + 0.5 * dt * ay2, vz + 0.5 * dt * az2,
          k_drag, ax3, ay3, az3);
    accel(vx + dt * ax3, vy + dt * ay3, vz + dt * az3, k_drag, ax4, ay4, az4);

    // 位置增量 = dt/6 * (v1 + 2*v2 + 2*v3 + v4)，其中 v2 = v + dt/2*a1，v3 = v + dt/2*a2，v4 = v + dt*a3
    x += (dt / 6.0) * (vx + 2.0 * (vx + 0.5 * dt * ax1) + 2.0 * (vx + 0.5 * dt * ax2) + (vx + dt * ax3));
    y += (dt / 6.0) * (vy + 2.0 * (vy + 0.5 * dt * ay1) + 2.0 * (vy + 0.5 * dt * ay2) + (vy + dt * ay3));
    z += (dt / 6.0) * (vz + 2.0 * (vz + 0.5 * dt * az1) + 2.0 * (vz + 0.5 * dt * az2) + (vz + dt * az3));

    vx += (dt / 6.0) * (ax1 + 2.0 * ax2 + 2.0 * ax3 + ax4);
    vy += (dt / 6.0) * (ay1 + 2.0 * ay2 + 2.0 * ay3 + ay4);
    vz += (dt / 6.0) * (az1 + 2.0 * az2 + 2.0 * az3 + az4);
  }
};

// 跟踪器送来的前哨站模型（odom 系，原点在 pitch 轴）
struct OutpostModelInput
{
  bool valid = false;         // 模型有效（圆心、相位已初始化且非 LOST）
  bool spin_locked = false;   // 转向已锁定（决定能否预测开火；false 时只预瞄不开火）
  double xc = 0.0, yc = 0.0, za = 0.0;
  double phase_yaw = 0.0;     // 模型角 yaw：第 i 块板模型角 = phase_yaw + i*2π/3
  double v_yaw = 0.0;         // 模型角速度 rad/s
  double radius = 0.2765;
  double dz[3] = {0.0, 0.102, 0.204};  // 各板相对 za 的高度偏移
  double stamp = 0.0;         // 模型对应时刻（与 now 同一时钟）
};

struct HeavyPlannerParams
{
  // ---- 预瞄策略 ----
  std::string stance_mode = "fixed";   // "fixed" 纯站桩不动 | "pitch_step" yaw 不动 + pitch 三档步进
  bool lock_fixed_stance = true;       // fixed 模式下预瞄收敛后锁定不变（真·站桩不动）
  double lock_after_s = 1.0;           // 首次拿到有效圆心后的收敛时长 s：期间允许平滑收敛，之后彻底锁死
  double yaw_filter_tau = 0.5;         // lock_fixed_stance=false 时的方位低通时间常数 s
  double yaw_offset_deg = 0.0;         // 预瞄方位角相对圆心方位固定偏置 deg
  double fixed_dz_offset = 0.0;        // fixed 模式在中位板高度基础上加的额外高度偏置 m
  double pitch_trim_deg = 0.0;         // 俯仰角全局微调 deg

  double plate_spacing = 0.102;        // 相邻板物理高度差 m（0 表示关闭高度差整数倍吸附）
  double base_z_filter_tau = 0.25;     // 基准高度 za 低通平滑时间常数 s

  BallisticParams ballistic;

  // ---- 命中窗口门限（在“子弹到达目标射程时刻”的预测位置处判定）----
  double w_gate = 0.045;               // 弹道竖直平面与板中心的最大横向偏差 m（板半宽 0.0675）
  double z_gate = 0.030;               // 弹丸到达高度与目标板高度的最大误差 m（板半高 0.0625）
  double max_facing_deg = 55.0;        // 只打正面：板外法线与指向枪方向夹角上限 deg

  // ---- 重云台停稳门控 ----
  double yaw_settle_tol_deg = 0.4;     // 云台真实方位角与预瞄方位角最大偏差 deg
  double pitch_settle_tol_deg = 0.3;   // 云台真实俯仰角与预瞄俯仰角最大偏差 deg
  double settle_hold_s = 0.05;         // 必须连续满足停稳容差这么久才允许开火 s

  // pitch_step 换档滞回：当前驻留板比其它板多给的“剩余到达时间奖励” s，防止在两块板之间来回跳档
  double pitch_step_switch_bonus_s = 0.15;
  double stance_pitch_filter_tau = 0.08;  // pitch_step 档位内俯仰指令平滑时间常数 s

  // ---- 时间延迟补偿 ----
  double shoot_delay = 0.0;            // 扳机触发到弹丸离开枪口的延迟 s
  double extra_lead_s = 0.0;           // 额外时间提前量 s（实测脱靶方向标定用）
  double max_stamp_age_s = 0.15;       // Target 消息最大允许龄期 s，超过不发射

  // ---- 点射节奏与 42mm 热量保护 ----
  bool fire_pacing_enabled = true;     // true：脉冲点射；false：窗口内连续 fire=true（测试上限用）
  double shot_min_interval = 0.12;     // 两次击发脉冲的最小间隔 s
  double pulse_duration = 0.03;        // 单发脉冲持续时长 s（须小于模拟器 1/fire_rate_hz）
  int max_shots_per_window = 2;        // 每个连续窗口最多发射几发
  double window_merge_gap_s = 0.12;    // 窗口内短暂抖断小于此时长不拆成两扇窗口（相邻两块板间隔约 0.7s）
  bool heat_guard_enabled = true;
  double heat_per_shot = 100.0;        // 每发 42mm 增加热量
  double heat_cool_rate = 100.0;       // 每秒冷却热量
  double heat_limit_safe = 290.0;      // 安全热量阈值（官方 300 留裕度）
};

struct HeavyPlannerOutput
{
  bool stance_valid = false;
  double stance_yaw = 0.0;        // 预瞄方位角（数学 yaw，rad）
  double stance_pitch = 0.0;      // 预瞄俯仰角（rad，抬头正）
  bool fire = false;
  bool window_open = false;       // 是否有候选板处于命中窗口（未考虑停稳/热量节流）
  bool settled = false;           // 云台是否已到位并驻留足够时间
  int best_plate = -1;
  double best_w_err = 0.0;        // 最佳候选到达时刻横向偏差 m
  double best_z_err = 0.0;        // 最佳候选到达时刻竖直偏差 m（正=弹丸偏高）
  double best_fly_time = 0.0;
  double next_window_eta = -1.0;  // 距下一扇窗口开启的预计秒数（-1 表示未来 3s 内没有）
  double heat = 0.0;
  int shots_in_window = 0;
  std::uint64_t total_shots = 0;
  std::uint64_t window_count = 0;           // 已结束的完整窗口数
  double last_window_duration_ms = 0.0;     // 上一扇窗口持续时长 ms
  double avg_window_duration_ms = 0.0;      // 平均窗口持续时长 ms
};

class HeavyOutpostPlanner
{
public:
  explicit HeavyOutpostPlanner(const HeavyPlannerParams & p = HeavyPlannerParams())
  : params_(p), ballistics_(p.ballistic)
  {
    reset();
  }

  void setParams(const HeavyPlannerParams & p)
  {
    const bool mode_changed =
      (p.stance_mode != params_.stance_mode) ||
      (p.lock_fixed_stance != params_.lock_fixed_stance);
    params_ = p;
    ballistics_.setParams(p.ballistic);
    if (mode_changed) {
      // 在线切换预瞄策略时清空模式相关的姿态锁/档位/驻留状态，避免残留上一模式的锁角；
      // 热量与累计统计属于物理过程量，不随模式切换清零。
      initialized_planner_ = false;
      first_valid_time_ = -1.0;
      za_filter_valid_ = false;
      settled_since_ = -1.0;
      pulse_until_ = -1.0;
      next_shot_time_ = -1.0;
      shots_in_window_ = 0;
      window_inactive_since_ = -1.0;
      active_step_plate_ = -1;
    }
  }

  const HeavyPlannerParams & params() const { return params_; }

  void reset()
  {
    initialized_planner_ = false;
    first_valid_time_ = -1.0;
    stance_yaw_ = 0.0;
    stance_pitch_ = 0.0;
    za_filtered_ = 0.0;
    za_filter_valid_ = false;
    last_update_time_ = -1.0;
    settled_since_ = -1.0;
    pulse_until_ = -1.0;
    next_shot_time_ = -1.0;
    heat_ = 0.0;
    shots_in_window_ = 0;
    window_inactive_since_ = -1.0;
    window_episode_active_ = false;
    episode_open_time_s_ = 0.0;
    total_shots_ = 0;
    window_count_ = 0;
    last_window_ms_ = 0.0;
    sum_window_ms_ = 0.0;
    active_step_plate_ = -1;
  }

  // 计算模型第 i 块板在时刻 t 的位置与模型相位角 theta_i（与 OutpostTracker::hArmorXYZ 完全一致）
  void plateAt(const OutpostModelInput & m, const double dz_eff[3], double za_eff,
               int i, double t, double & px, double & py, double & pz,
               double & theta) const
  {
    theta = m.phase_yaw + m.v_yaw * (t - m.stamp) + i * (2.0 * kPi / 3.0);
    px = m.xc - m.radius * std::cos(theta);
    py = m.yc - m.radius * std::sin(theta);
    pz = za_eff + dz_eff[i];
  }

  HeavyPlannerOutput update(double now, const OutpostModelInput & m,
                            bool has_gimbal_feedback,
                            double actual_yaw_math, double actual_pitch)
  {
    HeavyPlannerOutput out;
    double dt = 0.01;
    if (last_update_time_ >= 0.0 && now > last_update_time_) {
      dt = std::min(now - last_update_time_, 0.2);
    }
    last_update_time_ = now;

    // 1. 热量冷却
    heat_ = std::max(0.0, heat_ - params_.heat_cool_rate * dt);

    if (!m.valid || m.radius <= 0.05 || !std::isfinite(m.xc) || !std::isfinite(m.yc)) {
      out.fire = false;
      out.heat = heat_;
      settled_since_ = -1.0;
      window_episode_active_ = false;
      return out;
    }

    // 2. 高度基准平滑 + 高度差按物理间距吸附到 plate_spacing 整数倍
    if (!za_filter_valid_ || std::abs(m.za - za_filtered_) > 0.15) {
      za_filtered_ = m.za;
      za_filter_valid_ = true;
    } else {
      const double alpha_z = 1.0 - std::exp(-dt / std::max(params_.base_z_filter_tau, 1e-3));
      za_filtered_ += alpha_z * (m.za - za_filtered_);
    }
    const double za_eff = za_filtered_;
    double dz_eff[3];
    for (int i = 0; i < 3; ++i) {
      double d = m.dz[i];
      if (params_.plate_spacing > 1e-6) {
        const double k = std::clamp(std::round(d / params_.plate_spacing), -2.0, 2.0);
        d = k * params_.plate_spacing;
      }
      dz_eff[i] = d;
    }

    // 3. 预瞄 yaw（圆心方位角 + 固定偏置）。前 lock_after_s 秒为收敛期，之后若配置锁定则完全不动。
    if (first_valid_time_ < 0.0) first_valid_time_ = now;
    const bool fixed_locked = (params_.stance_mode != "pitch_step") &&
      params_.lock_fixed_stance && (now - first_valid_time_ >= params_.lock_after_s);
    const double c_yaw = std::atan2(m.yc, m.xc);
    const double want_yaw = wrapPi(c_yaw + deg2rad(params_.yaw_offset_deg));
    if (!initialized_planner_) {
      stance_yaw_ = want_yaw;
    } else if (!fixed_locked) {
      const double alpha_y = 1.0 - std::exp(-dt / std::max(params_.yaw_filter_tau, 1e-3));
      stance_yaw_ = wrapPi(stance_yaw_ + alpha_y * shortestAngularDistance(stance_yaw_, want_yaw));
    }

    const double cs = std::cos(stance_yaw_), sn = std::sin(stance_yaw_);
    const double c_par = m.xc * cs + m.yc * sn;
    const double c_perp = -m.xc * sn + m.yc * cs;
    const double chord_half = std::sqrt(std::max(0.0, m.radius * m.radius - c_perp * c_perp));
    const double s_near = std::max(0.2, c_par - chord_half);

    // 4. 预瞄 pitch
    if (params_.stance_mode != "pitch_step") {
      if (!fixed_locked) {
        double h_sorted[3] = {za_eff + dz_eff[0], za_eff + dz_eff[1], za_eff + dz_eff[2]};
        std::sort(h_sorted, h_sorted + 3);
        const double z_aim = h_sorted[1] + params_.fixed_dz_offset;  // 中位高度那一块真板
        const BallisticSolution sol =
          ballistics_.solveLowArc(stance_yaw_, s_near * cs, s_near * sn, z_aim);
        if (sol.fly_time > 0.0) {
          const double target_p = sol.pitch + deg2rad(params_.pitch_trim_deg);
          const double alpha_p = !initialized_planner_ ? 1.0 :
            (1.0 - std::exp(-dt / std::max(params_.stance_pitch_filter_tau, 1e-3)));
          stance_pitch_ += alpha_p * (target_p - stance_pitch_);
        }
      }
    } else {
      // pitch_step：yaw 永远不动，只把 pitch 步进到“下一次到达发射线”的那块板的高度。
      // 为避免两块板切换边界来回跳：选择“预计到达时间 - 当前锁定奖励”最小的板。
      const double omega_abs = std::abs(m.v_yaw);
      const double period = omega_abs > 1e-3 ? (2.0 * kPi / omega_abs) : 2.5;
      const double r = m.radius;
      const double half_win_s = std::clamp(params_.w_gate / std::max(r * omega_abs, 0.05), 0.02, 0.25);

      int best_idx = -1;
      double best_cost = 1e9;
      double best_t_cross = now;
      for (int i = 0; i < 3; ++i) {
        const double tc = nextNearCrossingTime(m, stance_yaw_, i, now - half_win_s, period);
        const double arrive_in = tc - now;
        const double cost = arrive_in - (i == active_step_plate_ ? params_.pitch_step_switch_bonus_s : 0.0);
        if (cost < best_cost) {
          best_cost = cost;
          best_idx = i;
          best_t_cross = tc;
        }
      }
      if (best_idx >= 0) active_step_plate_ = best_idx;

      // 在该板下次过线位置（或当前过线位置）处解它自己的高度弹道
      double px = 0, py = 0, pz = 0, th = 0;
      plateAt(m, dz_eff, za_eff, active_step_plate_, best_t_cross, px, py, pz, th);
      const double s_target = std::max(0.2, px * cs + py * sn);
      const BallisticSolution sol =
        ballistics_.solveLowArc(stance_yaw_, s_target * cs, s_target * sn, pz);
      if (sol.fly_time > 0.0) {
        const double target_p = sol.pitch + deg2rad(params_.pitch_trim_deg);
        const double alpha_p = !initialized_planner_ ? 1.0 :
          (1.0 - std::exp(-dt / std::max(params_.stance_pitch_filter_tau, 1e-3)));
        stance_pitch_ += alpha_p * (target_p - stance_pitch_);
      }
    }
    initialized_planner_ = true;

    out.stance_valid = true;
    out.stance_yaw = stance_yaw_;
    out.stance_pitch = stance_pitch_;

    // 5. 重云台停稳判定（必须用真实反馈角度检查，没反馈绝不开火）
    const double eval_yaw = has_gimbal_feedback ? actual_yaw_math : stance_yaw_;
    const double eval_pitch = has_gimbal_feedback ? actual_pitch : stance_pitch_;
    const double yaw_err = shortestAngularDistance(actual_yaw_math, stance_yaw_);
    const double pitch_err = actual_pitch - stance_pitch_;
    const bool within_tol = has_gimbal_feedback &&
      std::abs(yaw_err) <= deg2rad(params_.yaw_settle_tol_deg) &&
      std::abs(pitch_err) <= deg2rad(params_.pitch_settle_tol_deg);
    if (within_tol) {
      if (settled_since_ < 0.0) settled_since_ = now;
    } else {
      settled_since_ = -1.0;
    }
    const bool settled = within_tol && (now - settled_since_ >= params_.settle_hold_s);
    out.settled = settled;

    // 6. 命中窗口判定：在“子弹到达目标射程的时刻”检查三块板谁正好落在当前枪口弹道上
    auto evalCandidateAt = [&](double t_trigger, double ref_yaw, double ref_pitch,
                               double & best_w, double & best_ze, double & best_ft,
                               int & best_idx) -> bool
    {
      bool found = false;
      double best_score = 1e9;
      best_idx = -1;
      for (int i = 0; i < 3; ++i) {
        double tof = s_near / std::max(params_.ballistic.v0, 1.0);
        double px = 0, py = 0, pz = 0, th = 0, w = 0, z_b = 0;
        bool ok = true;
        for (int it = 0; it < 3; ++it) {
          const double t_hit = t_trigger + tof;
          plateAt(m, dz_eff, za_eff, i, t_hit, px, py, pz, th);
          const double s = px * std::cos(ref_yaw) + py * std::sin(ref_yaw);
          w = -px * std::sin(ref_yaw) + py * std::cos(ref_yaw);
          double t_traj = 0.0;
          if (!ballistics_.trajectoryAtRange(ref_pitch, ref_yaw, s, z_b, t_traj) || t_traj <= 0.0) {
            ok = false;
            break;
          }
          tof = t_traj;
        }
        if (!ok) continue;
        const double z_err = z_b - pz;

        // 板外法线（径向背离圆心）与“板指向枪”的水平单位向量点积：>0 表示正面朝枪一侧
        const double nx = -std::cos(th), ny = -std::sin(th);
        const double gun_dist = std::max(std::hypot(px, py), 1e-3);
        const double face_cos = nx * (-px / gun_dist) + ny * (-py / gun_dist);

        if (std::abs(w) <= params_.w_gate && std::abs(z_err) <= params_.z_gate &&
            face_cos >= std::cos(deg2rad(params_.max_facing_deg)))
        {
          const double score = std::hypot(w / std::max(params_.w_gate, 1e-4),
                                          z_err / std::max(params_.z_gate, 1e-4));
          if (score < best_score) {
            best_score = score;
            best_w = w;
            best_ze = z_err;
            best_ft = tof;
            best_idx = i;
            found = true;
          }
        }
      }
      return found;
    };

    const double trigger_base = now + params_.shoot_delay + params_.extra_lead_s;
    double bw = 0, bz = 0, bft = 0;
    int bidx = -1;
    const bool candidate_hit = evalCandidateAt(trigger_base, eval_yaw, eval_pitch, bw, bz, bft, bidx);

    const double stamp_age = now - m.stamp;
    const bool msg_fresh = (stamp_age <= params_.max_stamp_age_s) && (stamp_age >= -0.05);
    const bool window_open = candidate_hit && m.spin_locked && msg_fresh;
    out.window_open = window_open;
    if (candidate_hit) {
      out.best_plate = bidx;
      out.best_w_err = bw;
      out.best_z_err = bz;
      out.best_fly_time = bft;
    }

    // 窗口持续时长统计：合并窗口内部小于 window_merge_gap_s 的短暂抖断，得到真实物理窗口宽度
    if (window_open) {
      if (!window_episode_active_) {
        window_episode_active_ = true;
        episode_open_time_s_ = 0.0;
        shots_in_window_ = 0;
      }
      episode_open_time_s_ += dt;
      window_inactive_since_ = -1.0;
    } else if (window_episode_active_) {
      if (window_inactive_since_ < 0.0) window_inactive_since_ = now;
      if (now - window_inactive_since_ >= params_.window_merge_gap_s) {
        last_window_ms_ = episode_open_time_s_ * 1000.0;
        sum_window_ms_ += last_window_ms_;
        ++window_count_;
        window_episode_active_ = false;
        episode_open_time_s_ = 0.0;
        shots_in_window_ = 0;
      }
    }
    out.window_count = window_count_;
    out.last_window_duration_ms = last_window_ms_;
    out.avg_window_duration_ms = window_count_ > 0 ? (sum_window_ms_ / window_count_) : 0.0;

    // 7. 点射节流与热量门控
    bool fire_now = false;
    if (params_.fire_pacing_enabled) {
      if (now < pulse_until_) {
        fire_now = true;
      } else {
        fire_now = false;
        const bool heat_ok = !params_.heat_guard_enabled ||
          (heat_ + params_.heat_per_shot <= params_.heat_limit_safe + 1e-9);
        const bool interval_ok = (next_shot_time_ < 0.0) || (now >= next_shot_time_);
        const bool burst_ok = (shots_in_window_ < params_.max_shots_per_window);
        if (window_open && settled && heat_ok && interval_ok && burst_ok) {
          fire_now = true;
          pulse_until_ = now + params_.pulse_duration;
          next_shot_time_ = now + std::max(params_.shot_min_interval, params_.pulse_duration + 0.005);
          heat_ += params_.heat_per_shot;
          shots_in_window_ += 1;
          total_shots_ += 1;
        }
      }
    } else {
      fire_now = window_open && settled;
    }

    out.fire = fire_now;
    out.heat = heat_;
    out.shots_in_window = shots_in_window_;
    out.total_shots = total_shots_;

    // 8. 距下一扇窗口开启的预计时间（诊断用）
    if (window_open) {
      out.next_window_eta = 0.0;
    } else if (m.spin_locked) {
      for (double tau = 0.02; tau <= 3.0; tau += 0.02) {
        double tw = 0, tz = 0, tft = 0;
        int ti = -1;
        if (evalCandidateAt(now + params_.shoot_delay + tau, stance_yaw_, stance_pitch_,
                            tw, tz, tft, ti))
        {
          out.next_window_eta = tau;
          break;
        }
      }
    }

    return out;
  }

private:
  HeavyPlannerParams params_;
  HeavyBallistics ballistics_;

  bool initialized_planner_ = false;
  double first_valid_time_ = -1.0;
  double stance_yaw_ = 0.0;
  double stance_pitch_ = 0.0;
  double za_filtered_ = 0.0;
  bool za_filter_valid_ = false;
  double last_update_time_ = -1.0;

  double settled_since_ = -1.0;
  double pulse_until_ = -1.0;
  double next_shot_time_ = -1.0;

  double heat_ = 0.0;
  int shots_in_window_ = 0;
  double window_inactive_since_ = -1.0;
  bool window_episode_active_ = false;
  double episode_open_time_s_ = 0.0;
  std::uint64_t total_shots_ = 0;

  std::uint64_t window_count_ = 0;
  double last_window_ms_ = 0.0;
  double sum_window_ms_ = 0.0;

  int active_step_plate_ = -1;

  // 求第 plate_id 块板在 [t_start, t_start + period + 0.5] 内第一次在近侧穿过方位线
  // stance_yaw 的时刻（w=0 线性插值求根）。找不到则返回 now + period。
  double nextNearCrossingTime(const OutpostModelInput & m, double stance_yaw,
                             int plate_id, double t_start, double period) const
  {
    const double cs = std::cos(stance_yaw), sn = std::sin(stance_yaw);
    const double c_par = m.xc * cs + m.yc * sn;
    auto posXY = [&](double t, double & px, double & py) {
      const double theta = m.phase_yaw + m.v_yaw * (t - m.stamp) + plate_id * (2.0 * kPi / 3.0);
      px = m.xc - m.radius * std::cos(theta);
      py = m.yc - m.radius * std::sin(theta);
    };
    auto lateralW = [&](double t) -> double {
      double px, py;
      posXY(t, px, py);
      return -px * sn + py * cs;
    };

    double t_prev = t_start;
    double w_prev = lateralW(t_prev);
    constexpr double step = 0.01;
    for (double t = t_start + step; t <= t_start + period + 0.5; t += step) {
      const double w = lateralW(t);
      if (((w_prev <= 0.0 && w >= 0.0) || (w_prev >= 0.0 && w <= 0.0)) && w != w_prev) {
        const double frac = std::abs(w_prev) / (std::abs(w_prev) + std::abs(w));
        const double t_root = t_prev + frac * (t - t_prev);
        double px, py;
        posXY(t_root, px, py);
        if ((px * cs + py * sn) < c_par) return t_root;  // 只取靠近枪这一侧的交点
      }
      t_prev = t;
      w_prev = w;
    }
    return t_start + period;
  }
};

}  // namespace heavy
}  // namespace rm_auto_aim

#endif  // GIMBAL_CONTROLLER__HEAVY_OUTPOST_PLANNER_HPP_
