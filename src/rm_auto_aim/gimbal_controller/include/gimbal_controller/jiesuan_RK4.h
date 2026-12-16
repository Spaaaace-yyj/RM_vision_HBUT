#ifndef JIESUAN_RK4_H
#define JIESUAN_RK4_H

#include <cmath>

// 和yaml参数一一对应
struct param
{
    double v0;         // 初速度 m/s
    double cd;         // 风阻系数
    double mass;       // 弹丸质量 kg
    double radius;     // 半径 m
    double rho;        // 空气密度
    double g;          // 重力加速度
    double delay;      // 云台延迟 s
    int max_iter;      // 迭代最大次数
    double pitch_min;  // 俯仰下限 rad
    double pitch_max;  // 俯仰上限 rad
};

// 输出结果
struct AimResult
{
    double yaw;
    double pitch;
    bool converged;
    double fly_time;    // 是否收敛成功
};

struct State //存放变化率
{   double x,y,z;
    double vx,vy,vz;
};

class BallisticSolver
{
public:
    BallisticSolver(const param& param);//传入参数

    // 核心接口：枪口坐标、目标坐标，返回瞄准角
    AimResult solve(double gun_x, double gun_y, double gun_z,
                    double target_x, double target_y, double target_z);

private:
    param param_;
    double area_;      // 弹丸横截面积，内部预先算好

    // RK4 正向仿真，给定发射俯仰pitch，看t时刻弹丸位置
    // 返回：弹丸飞行到目标水平距离时的z高度
    State derivative(const State& s, const param& p);
    State rk4_step(const State& s, double dt, const param& p);
    double simulate_height(double pitch, double dx, double dy, double gun_z,double& out_fly_time);//模拟看不同pitch下飞到哪里，求z
};

#endif // JIESUAN_RK4_H
