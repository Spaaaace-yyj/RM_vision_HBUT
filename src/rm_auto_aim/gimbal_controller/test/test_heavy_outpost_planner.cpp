// 重装前哨站吊射规划器的独立单元测试（无 ROS 依赖）。
// 编译运行（单行执行）：
//   g++ -std=c++17 -O2 -Wall -Wextra -I src/rm_auto_aim/gimbal_controller/include src/rm_auto_aim/gimbal_controller/test/test_heavy_outpost_planner.cpp -o /tmp/test_heavy_outpost_planner && /tmp/test_heavy_outpost_planner

#include "gimbal_controller/heavy_outpost_planner.hpp"

#include <cmath>
#include <cstdio>
#include <random>
#include <string>

using namespace rm_auto_aim::heavy;

static int g_failures = 0;

#define CHECK_TRUE(cond, msg) do { \
  if (!(cond)) { \
    std::printf("[FAIL] %s:%d %s\n", __FILE__, __LINE__, (msg)); \
    ++g_failures; \
  } \
} while (0)

struct Vec3 { double x, y, z; };
static double dot(const Vec3 & a, const Vec3 & b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

// 真实前哨站第 i 块板在某模型相位 theta_base 下的位姿（与模拟器 outpost.xml + tracker 模型一致）
struct PlatePose {
  Vec3 center;
  Vec3 n, t, b;  // 板局部 X(外法线，下倾 15°)、Y(水平切向)、Z(板面向上)
};

static PlatePose truePlateAtPhase(int i, double theta_base, double xc, double yc,
                                  double r, double z0, double spacing)
{
  const double theta = theta_base + i * (2.0 * kPi / 3.0);
  // hArmorXYZ: P = C - r*(cosθ, sinθ) => 圆心指向板的径向单位向量 e_r = (-cosθ, -sinθ)
  const double er_x = -std::cos(theta), er_y = -std::sin(theta);
  const double tilt = deg2rad(15.0);
  PlatePose p;
  p.center = {xc + r * er_x, yc + r * er_y, z0 + spacing * i};
  p.n = {er_x * std::cos(tilt), er_y * std::cos(tilt), -std::sin(tilt)};
  p.t = {-er_y, er_x, 0.0};
  p.b = {-er_x * std::sin(tilt), -er_y * std::sin(tilt), std::cos(tilt)};
  return p;
}

// 独立 RK4 正向积分一颗子弹，判断是否在飞行途中撞到三块真板之一（3D 有向包围盒 + 弹丸半径）
static bool integrateBulletHit(double t_launch, Vec3 muzzle, Vec3 vel_init,
                               double cd, double g, double proj_r, double proj_m, double rho,
                               double theta_at_launch, double omega,
                               double xc, double yc, double r, double z0, double spacing)
{
  const double k = 0.5 * rho * cd * kPi * proj_r * proj_r / proj_m;
  Vec3 pos = muzzle, vel = vel_init;
  const double dt = 0.0005;

  for (int step = 0; step < 8000; ++step) {
    auto acc = [&](const Vec3 & v) -> Vec3 {
      const double sp = std::sqrt(dot(v, v));
      return {-k * sp * v.x, -k * sp * v.y, -k * sp * v.z - g};
    };
    const Vec3 a1 = acc(vel);
    const Vec3 v2 = {vel.x + 0.5 * dt * a1.x, vel.y + 0.5 * dt * a1.y, vel.z + 0.5 * dt * a1.z};
    const Vec3 a2 = acc(v2);
    const Vec3 v3 = {vel.x + 0.5 * dt * a2.x, vel.y + 0.5 * dt * a2.y, vel.z + 0.5 * dt * a2.z};
    const Vec3 a3 = acc(v3);
    const Vec3 v4 = {vel.x + dt * a3.x, vel.y + dt * a3.y, vel.z + dt * a3.z};
    const Vec3 a4 = acc(v4);

    pos.x += (dt / 6.0) * (vel.x + 2 * v2.x + 2 * v3.x + v4.x);
    pos.y += (dt / 6.0) * (vel.y + 2 * v2.y + 2 * v3.y + v4.y);
    pos.z += (dt / 6.0) * (vel.z + 2 * v2.z + 2 * v3.z + v4.z);
    vel.x += (dt / 6.0) * (a1.x + 2 * a2.x + 2 * a3.x + a4.x);
    vel.y += (dt / 6.0) * (a1.y + 2 * a2.y + 2 * a3.y + a4.y);
    vel.z += (dt / 6.0) * (a1.z + 2 * a2.z + 2 * a3.z + a4.z);

    if (pos.z < 0.0) return false;

    const double t_now = t_launch + (step + 1) * dt;
    const double theta_now = theta_at_launch + omega * (t_now - t_launch);
    for (int i = 0; i < 3; ++i) {
      const PlatePose p = truePlateAtPhase(i, theta_now, xc, yc, r, z0, spacing);
      const Vec3 d = {pos.x - p.center.x, pos.y - p.center.y, pos.z - p.center.z};
      if (std::abs(dot(d, p.n)) <= (0.012 + proj_r) &&
          std::abs(dot(d, p.t)) <= (0.0675 + proj_r) &&
          std::abs(dot(d, p.b)) <= (0.0625 + proj_r)) {
        return true;
      }
    }
  }
  return false;
}

static void testBallistics()
{
  std::printf("=== 测试 1：弹道解算精度与低抛支选择 ===\n");
  BallisticParams bp;
  bp.v0 = 16.5;
  bp.muzzle_forward = 0.48;
  bp.muzzle_up = 0.0;
  bp.drag_cd = 0.0;
  HeavyBallistics bal(bp);

  const double distances[] = {2.5, 3.725, 4.5, 6.0};
  const double heights[] = {0.204, 0.306, 0.408};
  double max_err = 0.0;
  for (double yaw : {0.0, 0.5, -0.7}) {
    for (double S : distances) {
      for (double z : heights) {
        auto sol = bal.solveLowArc(yaw, S * std::cos(yaw), S * std::sin(yaw), z);
        double z_got = 0, tof = 0;
        bal.trajectoryAtRange(sol.pitch, yaw, S, z_got, tof);
        max_err = std::max(max_err, std::abs(z_got - z));
        CHECK_TRUE(sol.valid, "弹道解算应收敛");

        // 独立欧拉积分（10k 步/秒）从枪口 (L*cos p, L*sin p) 推进到水平距离 S 处的高度
        double ix = bp.muzzle_forward * std::cos(sol.pitch);
        double iz = bp.muzzle_forward * std::sin(sol.pitch);
        double ivz = bp.v0 * std::sin(sol.pitch);
        const double ivx = bp.v0 * std::cos(sol.pitch);
        const double dt = 1e-5;
        double it = 0;
        while (ix < S && it < 2.0) {
          iz += ivz * dt - 0.5 * bp.g * dt * dt;
          ivz -= bp.g * dt;
          ix += ivx * dt;
          it += dt;
        }
        CHECK_TRUE(std::abs(iz - z) < 5e-4, "独立欧拉积分高度与目标高度不一致（枪口偏移/模型错）");
        CHECK_TRUE(std::abs(it - sol.fly_time) < 1e-3, "独立积分飞行时间与 fly_time 不一致");
      }
    }
  }
  std::printf("无风阻最大高度误差: %.8f m\n", max_err);
  CHECK_TRUE(max_err < 1e-4, "无风阻弹道解误差超限");

  bp.drag_cd = 0.3;
  HeavyBallistics bal_drag(bp);
  double max_drag_err = 0.0;
  for (double S : distances) {
    for (double z : heights) {
      auto sol = bal_drag.solveLowArc(-0.5, S * std::cos(-0.5), S * std::sin(-0.5), z);
      double z_got = 0, tof = 0;
      bal_drag.trajectoryAtRange(sol.pitch, -0.5, S, z_got, tof);
      max_drag_err = std::max(max_drag_err, std::abs(z_got - z));
      CHECK_TRUE(sol.valid, "有风阻弹道未收敛");
    }
  }
  std::printf("带风阻(cd=0.3)最大高度误差: %.7f m\n", max_drag_err);
  CHECK_TRUE(max_drag_err < 2e-3, "有风阻弹道解误差超限");

  auto typical = bal.solveLowArc(0.0, 3.725, 0.0, 0.306);
  std::printf("典型工况(射程 3.725m, 中板高 0.306m, v0=16.5): 发射俯仰 %.2f°, 飞行时间 %.1f ms\n",
              typical.pitch * 180.0 / kPi, typical.fly_time * 1000.0);
}

struct SimResult {
  int shots = 0;
  int hits = 0;
  double window_avg_ms = 0;
  std::uint64_t windows = 0;
  double max_heat = 0;
  double gun_move_in_windows_deg = 0;  // 窗口开启期间云台实际转动的总角度（度）
  double mean_stance_yaw_err_deg = 0;
  double mean_stance_pitch_err_deg = 0;
};

static SimResult runClosedLoop(const std::string & mode, double servo_max_speed, double spin_omega,
                              double v0, double sim_cd, double planner_cd,
                              bool use_pacing, double noise_scale, double sim_seconds,
                              unsigned seed)
{
  HeavyPlannerParams pp;
  pp.stance_mode = mode;
  pp.lock_fixed_stance = (mode == "fixed");
  pp.ballistic.v0 = v0;
  pp.ballistic.drag_cd = planner_cd;
  pp.ballistic.g = 9.81;
  pp.ballistic.muzzle_forward = 0.48;
  pp.fire_pacing_enabled = use_pacing;
  pp.heat_guard_enabled = use_pacing;

  HeavyOutpostPlanner planner(pp);

  const double xc_true = 4.0, yc_true = 0.0, r_true = 0.275;
  const double z0_true = 0.204, spacing = 0.102;
  const double theta0_true = 0.35;

  double gun_yaw = 0.0, gun_pitch = 0.0;
  bool prev_fire_cmd = false;
  double last_shot_spawn_time = -1.0;
  const double sim_fire_rate_hz = 10.0;

  std::mt19937 rng(seed);
  std::normal_distribution<double> normal01(0.0, 1.0);

  SimResult res;
  const double dt_ctrl = 0.01;
  const double dt_phys = 0.0005;
  const int loop_steps = static_cast<int>(sim_seconds / dt_ctrl);
  HeavyPlannerOutput last_out;

  for (int step = 0; step < loop_steps; ++step) {
    const double t = step * dt_ctrl;

    OutpostModelInput m;
    m.valid = true;
    m.spin_locked = (t > 1.0);
    m.stamp = t;
    m.xc = xc_true + noise_scale * 0.015 * normal01(rng);
    m.yc = yc_true + noise_scale * 0.010 * normal01(rng);
    m.za = z0_true + noise_scale * 0.012 * normal01(rng);
    m.phase_yaw = theta0_true + spin_omega * m.stamp + noise_scale * 0.012 * normal01(rng);
    m.v_yaw = m.spin_locked ? (spin_omega + noise_scale * 0.015 * normal01(rng)) : 0.0;
    m.radius = 0.2765;
    m.dz[0] = 0.0;
    m.dz[1] = spacing + noise_scale * 0.008 * normal01(rng);
    m.dz[2] = 2.0 * spacing + noise_scale * 0.008 * normal01(rng);

    const auto out = planner.update(t, m, true, gun_yaw, gun_pitch);
    last_out = out;

    const int sub = static_cast<int>(dt_ctrl / dt_phys);
    double moved_yaw = 0.0, moved_pitch = 0.0;
    for (int s = 0; s < sub; ++s) {
      const double max_d = servo_max_speed * dt_phys;
      const double dy = std::clamp(std::remainder(out.stance_yaw - gun_yaw, 2.0 * kPi), -max_d, max_d);
      const double dp = std::clamp(out.stance_pitch - gun_pitch, -max_d, max_d);
      gun_yaw = wrapPi(gun_yaw + dy);
      gun_pitch += dp;
      moved_yaw += std::abs(dy);
      moved_pitch += std::abs(dp);
    }
    if (out.window_open) {
      res.gun_move_in_windows_deg += (moved_yaw + moved_pitch) * 180.0 / kPi;
    }
    res.mean_stance_yaw_err_deg +=
      std::abs(shortestAngularDistance(gun_yaw, out.stance_yaw)) * 180.0 / kPi / loop_steps;
    res.mean_stance_pitch_err_deg += std::abs(gun_pitch - out.stance_pitch) * 180.0 / kPi / loop_steps;

    const bool fire_cmd = out.fire;
    bool spawn_now = false;
    if (fire_cmd && !prev_fire_cmd) {
      spawn_now = true;
      last_shot_spawn_time = t;
    } else if (fire_cmd && prev_fire_cmd && (t - last_shot_spawn_time >= 1.0 / sim_fire_rate_hz)) {
      spawn_now = true;
      last_shot_spawn_time = t;
    }
    prev_fire_cmd = fire_cmd;

    if (spawn_now) {
      res.shots += 1;
      const double cp = std::cos(gun_pitch), sp = std::sin(gun_pitch);
      const Vec3 d = {cp * std::cos(gun_yaw), cp * std::sin(gun_yaw), sp};
      const Vec3 muzzle = {0.48 * d.x, 0.48 * d.y, 0.48 * d.z};
      const Vec3 vel = {v0 * d.x, v0 * d.y, v0 * d.z};
      const double theta_launch = theta0_true + spin_omega * t;
      if (integrateBulletHit(t, muzzle, vel, sim_cd, 9.81, 0.02125, 0.0445, 1.2,
                             theta_launch, spin_omega, xc_true, yc_true, r_true, z0_true, spacing)) {
        res.hits += 1;
      }
    }
    res.max_heat = std::max(res.max_heat, out.heat);
  }

  // 结束前沿未闭合的窗口也计入平均（小影响，直接用闭合窗口均值）
  res.window_avg_ms = last_out.avg_window_duration_ms;
  res.windows = last_out.window_count;
  return res;
}

static void printSim(const std::string & label, const SimResult & r, double seconds)
{
  const double hit_rate = r.shots > 0 ? (100.0 * r.hits / r.shots) : 0.0;
  std::printf(
    "%-44s | 发射 %3d 中 %3d 命中率 %5.1f%% | 窗口 %2llu 个 均长 %6.1f ms | 窗口内云台转动 %6.2f° | 最大热量 %5.1f | 命中率/分钟 %.1f\n",
    label.c_str(), r.shots, r.hits, hit_rate,
    static_cast<unsigned long long>(r.windows), r.window_avg_ms,
    r.gun_move_in_windows_deg, r.max_heat, r.hits * 60.0 / seconds);
}

int main()
{
  testBallistics();

  std::printf("\n=== 测试 2：闭环仿真（重云台慢伺服 + 42mm 低初速弹道 + 三块不同高度旋转靶）===\n");
  std::printf("几何：圆心距枪 4.0m，轨迹半径 0.275m，三板高度(odom) 0.204/0.306/0.408m，弹丸 42.5mm/44.5g\n\n");

  const double sec = 60.0;
  auto runAndAssert = [&](const std::string & label, const std::string & mode, double servo,
                          double omega, double noise, double min_rate_pct) {
    SimResult r = runClosedLoop(mode, servo, omega, 16.5, 0.0, 0.0, true, noise, sec, 1);
    printSim(label, r, sec);
    const double rate = r.shots > 0 ? (100.0 * r.hits / r.shots) : 0.0;
    CHECK_TRUE(r.shots >= 10, "测试工况下发射弹数过少");
    CHECK_TRUE(rate >= min_rate_pct, "闭环命中率低于预期门限");
    CHECK_TRUE(r.max_heat <= 290.01, "热量保护失效，热量超过安全阈值");
    return r;
  };

  runAndAssert("fixed(纯站桩) 快云台8.0rad/s 正转", "fixed", 8.0, 2.513, 0.0, 95.0);
  runAndAssert("fixed(纯站桩) 慢云台1.0rad/s 正转", "fixed", 1.0, 2.513, 0.0, 95.0);
  const SimResult f_slow = runAndAssert("fixed(纯站桩) 超慢云台0.4rad/s 正转", "fixed", 0.4, 2.513, 0.0, 95.0);
  runAndAssert("fixed(纯站桩) 慢云台1.0rad/s 反转(-2.513)", "fixed", 1.0, -2.513, 0.0, 95.0);
  const SimResult s_slow = runAndAssert("pitch_step(三档俯仰) 慢云台1.0rad/s 正转", "pitch_step", 1.0, 2.513, 0.0, 95.0);
  runAndAssert("pitch_step(三档俯仰) 超慢云台0.4rad/s 正转", "pitch_step", 0.4, 2.513, 0.0, 95.0);
  runAndAssert("pitch_step(三档俯仰) 慢云台1.0rad/s 反转(-2.513)", "pitch_step", 1.0, -2.513, 0.0, 95.0);

  // 结构性硬断言：
  // 1. 纯站桩窗口内云台必须纹丝不动；
  // 2. pitch_step 窗口数应显著多于 fixed（约 3 倍），验证“三档预瞄拓宽机会”确实生效。
  CHECK_TRUE(f_slow.gun_move_in_windows_deg < 1e-6, "fixed 纯站桩窗口内云台发生了运动");
  CHECK_TRUE(s_slow.windows > f_slow.windows * 2, "pitch_step 窗口数应明显多于 fixed");
  std::printf("\n--- 无热量节流（每窗口最多不限弹数，连续窗口信号）看理论窗口命中上限 ---\n");
  printSim("fixed 无节流 慢云台1.0 正转",
           runClosedLoop("fixed", 1.0, 2.513, 16.5, 0.0, 0.0, false, 0.0, sec, 1), sec);
  printSim("pitch_step 无节流 慢云台1.0 正转",
           runClosedLoop("pitch_step", 1.0, 2.513, 16.5, 0.0, 0.0, false, 0.0, sec, 1), sec);
  std::printf("\n--- 带观测噪声鲁棒性测试 ---\n");
  printSim("fixed 慢云台1.0 观测噪声1x",
           runClosedLoop("fixed", 1.0, 2.513, 16.5, 0.0, 0.0, true, 1.0, sec, 3), sec);
  printSim("pitch_step 慢云台1.0 观测噪声1x",
           runClosedLoop("pitch_step", 1.0, 2.513, 16.5, 0.0, 0.0, true, 1.0, sec, 3), sec);
  printSim("pitch_step 慢云台1.0 观测噪声2x",
           runClosedLoop("pitch_step", 1.0, 2.513, 16.5, 0.0, 0.0, true, 2.0, sec, 3), sec);
  std::printf("\n--- 有风阻失配鲁棒性（真实 cd=0.2，规划器仍按 cd=0）---\n");
  printSim("pitch_step 慢云台1.0 真cd0.2/模型cd0",
           runClosedLoop("pitch_step", 1.0, 2.513, 16.5, 0.2, 0.0, true, 1.0, sec, 4), sec);

  std::printf("\n--- 目标丢失边界测试（m.valid=false 必须 stance_valid=false 且停火）---\n");
  {
    HeavyPlannerParams hp;
    HeavyOutpostPlanner pl(hp);
    OutpostModelInput good;
    good.valid = true;
    good.spin_locked = true;
    good.xc = 4.0; good.yc = 0.0; good.za = 0.204;
    good.v_yaw = 2.513; good.radius = 0.275;
    for (int k = 0; k < 50; ++k) pl.update(k * 0.01, good, true, 0.0, 0.13);
    OutpostModelInput lost = good;
    lost.valid = false;
    auto out = pl.update(1.0, lost, true, 0.0, 0.13);
    CHECK_TRUE(!out.stance_valid, "丢失时 stance_valid 应为 false");
    CHECK_TRUE(!out.fire, "丢失时绝不能开火");
    CHECK_TRUE(!out.window_open, "丢失时窗口应关闭");
  }

  if (g_failures == 0) {
    std::printf("\n所有断言检查通过。\n");
    return 0;
  }
  std::printf("\n失败断言数: %d\n", g_failures);
  return 1;
}
