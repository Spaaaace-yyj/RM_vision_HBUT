#include "gimbal_controller/jiesuan_RK4.h"
#include <iostream>

BallisticSolver::BallisticSolver(const param& param)
: param_(param)
{
    // 圆球截面积 πr²
    area_ = M_PI * param_.radius * param_.radius;
}

State  BallisticSolver::derivative(const State& s, const param& p)//求导函数  把位置和速度变成，速度和加速度（即算变化率）
{
    State res{};
    double v = sqrt(s.vx*s.vx + s.vy*s.vy + s.vz*s.vz);
    if(v < 1e-9)
    {
        res.vx = 0; res.vy = 0; res.vz = -p.g;//此处是转换成加速度防止速度为0时
        return res;
    }
    // 阻力加速度 a_drag = -k * v * vec_v
    double k = 0.5 * p.rho * p.cd * this->area_ / p.mass;
    double ax = -k * v * s.vx;
    double ay = -k * v * s.vy;
    double az = -k * v * s.vz - p.g;//各个方向的加速度

    // 注意：这里返回的是 dv/dt, dz/dt
    res.x = s.vx;
    res.y = s.vy;
    res.z = s.vz;
    res.vx = ax;
    res.vy = ay;
    res.vz = az;//=存入res里
    return res;
}

State BallisticSolver::rk4_step(const State& s, double dt, const param& p)//RK4单步更新（即算每一步的变化率）
{
    State k1 = derivative(s, p);

    State s2;
    s2.x = s.x + k1.x * dt/2;//公式的前面的参数
    s2.y = s.y + k1.y * dt/2;
    s2.z = s.z + k1.z * dt/2;
    s2.vx = s.vx + k1.vx * dt/2;
    s2.vy = s.vy + k1.vy * dt/2;
    s2.vz = s.vz + k1.vz * dt/2;
    State k2 = derivative(s2, p);

    State s3;//s3,s2都是假想中点的斜率
    s3.x = s.x + k2.x * dt/2;
    s3.y = s.y + k2.y * dt/2;
    s3.z = s.z + k2.z * dt/2;
    s3.vx = s.vx + k2.vx * dt/2;
    s3.vy = s.vy + k2.vy * dt/2;
    s3.vz = s.vz + k2.vz * dt/2;
    State k3 = derivative(s3, p);

    State s4;
    s4.x = s.x + k3.x * dt;
    s4.y = s.y + k3.y * dt;
    s4.z = s.z + k3.z * dt;
    s4.vx = s.vx + k3.vx * dt;
    s4.vy = s.vy + k3.vy * dt;
    s4.vz = s.vz + k3.vz * dt;
    State k4 = derivative(s4, p);

    State next{};
    next.x  = s.x  + (dt/6.0)*(k1.x  + 2*k2.x  + 2*k3.x  + k4.x);//权重给1：2：2：1
    next.y  = s.y  + (dt/6.0)*(k1.y  + 2*k2.y  + 2*k3.y  + k4.y);
    next.z  = s.z  + (dt/6.0)*(k1.z  + 2*k2.z  + 2*k3.z  + k4.z);
    next.vx = s.vx + (dt/6.0)*(k1.vx + 2*k2.vx + 2*k3.vx + k4.vx);
    next.vy = s.vy + (dt/6.0)*(k1.vy + 2*k2.vy + 2*k3.vy + k4.vy);
    next.vz = s.vz + (dt/6.0)*(k1.vz + 2*k2.vz + 2*k3.vz + k4.vz);
    return next;
}

double BallisticSolver::simulate_height(double pitch, double dx, double dy, double gun_z, double& out_fly_time)//用不同pitch采用二分法看看最终z能不能跟装甲板撞击
{
    double yaw = atan2(dy, dx);
    State st{};//子弹状态
    st.x = 0; st.y = 0; st.z = 0;
    st.vx = param_.v0 * cos(pitch) * cos(yaw);
    st.vy = param_.v0 * cos(pitch) * sin(yaw);
    st.vz = param_.v0 * sin(pitch);

    double target_dist = sqrt(dx*dx + dy*dy);
    double dt = 0.005; // 步长
    int step = 0;      //  计数器

    while(true)
    {
        double cur_dist = sqrt(st.x*st.x + st.y*st.y);
        
        //  到达目标：记录时间并返回高度
        if(cur_dist >= target_dist)
        {
            out_fly_time = step * dt; //  记录精确飞到目标的时间
            return st.z;//返回子弹高度知道要抬高多少枪口与下面函数做配合
        }
        
        // 不再用固定 -0.05 m 的“地面”截断：目标可能低于枪口（例如仿真里
        // 四板 z=-0.12 m），否则低目标永远算不出解，只能退回直线瞄准。
        
        //  速度耗尽判定
        double v = sqrt(st.vx*st.vx + st.vy*st.vy + st.vz*st.vz);
        if(v < 1e-6)
        {
            break;
        }

        //  积分更新状态
        st = rk4_step(st, dt, param_);
        step++; //  只有真的飞了一步，时间才增加
    }

    return -100.0; // 撞地或失速
}

AimResult BallisticSolver::solve(double gun_x, double gun_y, double gun_z,
                                 double target_x, double target_y, double target_z)
{
    AimResult res{};//初始化里面的成员
    double dx = target_x - gun_x;//目标到枪口的x方向上的距离
    double dy = target_y - gun_y;
    double dz = target_z - gun_z;

    // yaw直接用水平夹角
    res.yaw = atan2(dy, dx);

    double low = param_.pitch_min;
    double high = param_.pitch_max;
    double target_z_rel = dz;//目标高度

    
    double high_err = 1e-3; // 高度误差阈值

    for (int iter = 0;iter<param_.max_iter; iter++)
    {
        double current_fly_time=0;
        double mid = (low + high) / 2.0;
        double z_sim = simulate_height(mid, dx, dy, gun_z,current_fly_time);

        //std::cout << "====== 第 " << iter << " 轮 ======" << std::endl;
        //std::cout << "尝试 pitch: " << mid << " | 模拟落点 z_sim: " << z_sim << " | 目标高度: " << target_z_rel << std::endl; 

        if(z_sim==-100){
            low=mid;
            continue;
        }
        double err = z_sim - target_z_rel;//加入误差判断看最后的情况符合不

        if (fabs(err) < high_err)
        {
            res.pitch = mid;
            res.converged = true;
            res.fly_time = current_fly_time;
            return res;
        }

        if (z_sim < target_z_rel)
        {
            // 弹丸飞得偏低，抬高pitch
            low = mid;
        }
        else
        {
            high = mid;
        }
    }

    // 迭代耗尽没收敛后的保障
    res.pitch = (low + high)/2.0;
    res.converged = false;
    res.fly_time = std::sqrt(dx*dx + dy*dy) / param_.v0;
    return res;
}