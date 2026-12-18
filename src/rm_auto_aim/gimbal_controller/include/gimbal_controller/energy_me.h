#ifndef ENERGY_ME_H
#define ENERGY_ME_H
#include <opencv2/opencv.hpp>
#include <deque>
#include <vector>

// 颜色阈值包
struct ColorParam
{
    bool is_red;
    cv::Scalar low1, high1;
    cv::Scalar low2, high2;

    // 单段（蓝色）
    ColorParam(cv::Scalar l1, cv::Scalar h1)
        : is_red(false), low1(l1), high1(h1), low2(0,0,0), high2(0,0,0)
    {}

    // 双段（红色）
    ColorParam(cv::Scalar l1, cv::Scalar h1, cv::Scalar l2, cv::Scalar h2)
        : is_red(true), low1(l1), high1(h1), low2(l2), high2(h2)
    {}
};

// 预配置红蓝
ColorParam RED(
    cv::Scalar(0,    80, 100),
    cv::Scalar(12,   255, 255),//第一套
    cv::Scalar(168,  80, 100),
    cv::Scalar(179,  255, 255)//第二套。组装起来成完成红色区间
);

ColorParam BLUE(
    cv::Scalar(90,   80, 100),
    cv::Scalar(130,  255, 255)
);

// 当前队伍：0 红，1 蓝
int team = 0;
ColorParam current_color = RED;
ColorParam switch_team(int team);     
cv::Mat build_mask(const cv::Mat& hsv, const ColorParam& param);




class RuneTracker
{
public:
    // 每帧调用：传入 5 个灯中心、能量中心、当前时间（秒）
    void update(const std::vector<cv::Point2f>& light_centers,
                const cv::Point2f& energy_center,
                double timestamp);

    // 预测：t_now 是当前时间，t_delay 是延迟，out 是预测相位
    bool predict(double t_now, double t_delay, double& out) const;

    // 调试用
    bool   has_fit()   const { return fit_valid_; }
    int    direction() const { return direction_; }
    double omega()     const { return w_; }
    double rmse()      const { return rmse_; }

private:
    // 一个采样点：时间 + 相位
    struct Sample { double t; double phase; };

    // ---- 状态 ----
    bool   has_last_ = false;
    double last_raw_phase_ = 0.0;         // 上一帧的原始相位

    std::deque<Sample> window_;           // 滑动窗口
    std::deque<int>    votes_;            // 方向投票

    int  direction_ = 0;                  // +1 / -1
    bool fit_valid_ = false;

    double A_ = 0, w_ = 1.94, phi_ = 0, B_ = 0;  // 拟合参数
    double t_ref_ = 0;                    // 拟合参考时间
    double rmse_  = 1e9;

    // ---- 内部函数 ----
    void   vote_direction(double diff);           // 方向投票
    bool   find_w();                          // 正弦拟合
    static double eval_sin(double A, double w, double phi, double B, double t);
    static double wrap(double a);                 // 角度压到 (-π, π]
};

#endif

