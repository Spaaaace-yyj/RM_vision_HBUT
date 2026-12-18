#include <opencv2/opencv.hpp>
#include <vector>
#include "gimbal_controller/energy_me.h"
#include <cmath>
#include <numeric>

// 常量：窗口长度、拟合参数范围
namespace {
constexpr double WINDOW_SEC  = 1.5;
constexpr size_t MAX_SAMPLES = 300;
constexpr double OMEGA_MIN = 1.880, OMEGA_MAX = 2.010;
constexpr double A_MIN = 0.70,  A_MAX = 1.10;
constexpr double B_MIN = 1.00,  B_MAX = 2.30;
constexpr double RMSE_MAX = 0.08;
constexpr double GATE_RESIDUAL = 0.35;
}

ColorParam switch_team(int team){
    if(team == 1){
        return BLUE;
    }
    else{
        return RED;
    }

}

cv::Mat build_mask(const cv::Mat &hsv, const ColorParam &param)//生成掩码函数
{
    cv::Mat mask1, mask2;
    cv::inRange(hsv, param.low1, param.high1, mask1);//二值化

    if (param.is_red)//当是红色时多生成一次
    {
        cv::inRange(hsv, param.low2, param.high2, mask2);
        return mask1 | mask2;//当两者都满足时才会生效
    }
    return mask1;
}
/*
cv::VideoCapture cap(0);

while (cap.isOpened())
{
    cv::Mat frame;
    cap >> frame;
    if (frame.empty()) break;

    current_color = switch_team(team);

    cv::Mat hsv;
    cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);

    cv::Mat mask = build_mask(hsv, current_color);
    cv::imshow("mask", mask);
    int key = cv::waitKey(1);
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5,5));//生成掩码块
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);//形态学处理

    std::vector<std::vector<cv::Point>> contours;//接收findContours得到的点
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    std::vector<cv::Point2f> light_centers;
    const double min_area = 20;
    const double max_area = 800;
    const double min_ratio = 0.3;
    const double max_ratio = 3.0;

    for (auto &cont : contours)//把二值化的find点拿出来筛选
    {
        double area = cv::contourArea(cont);
        if (area < min_area || area > max_area)
        continue;

        cv::RotatedRect rect = cv::minAreaRect(cont);//返回Rect有内部信息看这些再算长宽比判断是否符合的灯条形状
        float w = rect.size.width;
        float h = rect.size.height;
        float ratio = std::max(w, h) / std::min(w, h);//返回的长宽可能会错乱
        if (ratio < min_ratio || ratio > max_ratio)
        continue;

        cv::Point2f corners[4];
        rect.points(corners);//自动找四个角点存入
        for (int i = 0; i < 4; ++i)//可视化画出矩形
        {
           cv::line(frame, corners[i], corners[(i + 1) % 4], cv::Scalar(255, 0, 255), 2);
        }
        
        cv::Moments m = cv::moments(cont);
        if (m.m00 < 1e-6) continue;//最小约束防止除0崩溃
        cv::Point2f c(m.m10 / m.m00, m.m01 / m.m00);
        cv::circle(frame, c, 4, cv::Scalar(0,255,0), -1);//可视化画圆
        light_centers.push_back(c);
    }

    std::cout << "light count: " << light_centers.size() << "\n";//看筛选后的结果是不是5,因为有五个扇叶

    if (light_centers.size() != 5)
    {
        continue; // 数量不对直接跳过这一帧
    }

    cv::Point2f energy_center{0,0};
    for (auto &p : light_centers)//算整个能量机关的中心
    {
       energy_center.x += p.x;
       energy_center.y += p.y;
    }
    energy_center.x /= 5.0f;
    energy_center.y /= 5.0f;
    cv::circle(frame, energy_center, 4, cv::Scalar(0,255,0), -1);

    std::vector<float> angles;//存放各个方向角
    for (auto &p : light_centers)
    {
       float dx = p.x - energy_center.x;//每个灯相对于中心的水平偏移量
       float dy = p.y - energy_center.y;//每个灯相对于中心的竖直偏移量
       float ang = std::atan2(dy, dx);//相对于中心的方向角
       angles.push_back(ang);
    }
}
*/












// 把角度压到 (-π, π]
double RuneTracker::wrap(double a) {
    return std::remainder(a, 2.0 * CV_PI);
}

// 正弦模型求值
double RuneTracker::eval_sin(double A, double w, double phi, double B, double t) {
    return A * std::sin(w * t + phi) + B;
}

// 方向投票
void RuneTracker::vote_direction(double diff){// 这一帧比上一帧多了多少
    if (std::abs(diff) < 0.01) return;              // 差太小，不算，防止噪声
    votes_.push_back(diff > 0 ? +1 : -1);            // 大了记 +1，小了记 -1
    if (votes_.size() > 20) votes_.pop_front();      // 只留最近 20 票
    int sum = std::accumulate(votes_.begin(), votes_.end(), 0);      // 20 票求和
    if (std::abs(sum) >= 12)                         // 12 票以上一致
        direction_ = (sum > 0 ? +1 : -1);            // 确定方向
}
// 每帧入口
void RuneTracker::update(const std::vector<cv::Point2f>& centers,
                         const cv::Point2f& center,
                         double t)//5灯中心，能量中心，当前时间
{
    if (centers.size() != 5) return;   // 数量不对直接返回，不推入窗口(gai)

    // 1. 算 5 个原始相位
    std::vector<double> raws;
    for (auto& p : centers)
        raws.push_back(std::atan2(p.y - center.y, p.x - center.x));

    // 2. 选离上一帧最近的作为参考
    double raw_ref;
    if (!has_last_) { //判断是否有上一帧
        raw_ref = raws[0];//没有的话随便拿一个
    } else {
        double best = 1e9;
        raw_ref = raws[0];
        for (double a : raws) {
            double d = std::abs(wrap(a - last_raw_phase_));//和上一帧差多少
            if (d < best) { best = d; raw_ref = a; }//更少就更新  找到跟上一帧最近的
        }
    }

    // 3. 方向投票
    if (has_last_)
        vote_direction(wrap(raw_ref - last_raw_phase_));

    // 4. 解卷绕：接着上一帧数，不跳 2π，防止乱跳
    double phase = has_last_
                 ? last_raw_phase_ + wrap(raw_ref - last_raw_phase_)
                 : raw_ref;

    // 5. 换叶门控：拟合有效时，残差太大就丢弃
    if (fit_valid_) {                                  // 拟合有效时才有资格做门控
    double pred = eval_sin(A_, w_, phi_, B_, t - t_ref_);   // 预测这一帧该在哪
    if (std::abs(wrap(phase - pred)) > GATE_RESIDUAL)   // 实测和预测差太远
        return;                                             // 怀疑跟错了，丢弃这一帧
}

    // 6. 推入窗口
    last_raw_phase_ = raw_ref;
    has_last_ = true;
    window_.push_back({t, phase});
    while (!window_.empty() &&
           (t - window_.front().t > WINDOW_SEC || window_.size() > MAX_SAMPLES))//保证窗口里永远只有最近的数据
        window_.pop_front();

    // 7. 样本够 30 就拟合
    if (window_.size() >= 30)
        fit_valid_ = find_w();
}

// 正弦拟合：ω 网格搜索 + 线性最小二乘
bool RuneTracker::find_w()
{
    double t_ref = window_.back().t;//拿出窗口里的最新样本时间
    double best_rmse = 1e9;//先给定一个最大值之后每次有最优解的时候更新
    double bA = 0, bw = 0, bphi = 0, bB = 0;

    for (double w = OMEGA_MIN; w <= OMEGA_MAX; w += 0.001) {//把合法的w全部遍历一遍求最优解
        cv::Mat Amat((int)window_.size(), 3, CV_64F);//构造N行3列的double类型矩阵
        cv::Mat bmat((int)window_.size(), 1, CV_64F);

        for (int i = 0; i < (int)window_.size(); ++i) {
            double tp = window_[i].t - t_ref;//计算相对时间
            Amat.at<double>(i, 0) = std::sin(w * tp);
            Amat.at<double>(i, 1) = std::cos(w * tp);
            Amat.at<double>(i, 2) = 1.0;
            bmat.at<double>(i, 0) = window_[i].phase;//填写实测相位
        }//解方程组Amat · x = bmat

        cv::Mat x;
        if (!cv::solve(Amat, bmat, x, cv::DECOMP_SVD)) continue;//把求解的函数值放入x中

        double x1 = x.at<double>(0), x2 = x.at<double>(1), B = x.at<double>(2);//x.at<double>(0)对列向量就是取第 0 个元素
        double A = std::sqrt(x1*x1 + x2*x2);//解出A的值
        if (A < 1e-6) continue;
        double phi = std::atan2(x2, x1);//求出
        if (A < A_MIN || A > A_MAX) continue;
        if (B < B_MIN || B > B_MAX) continue;

        double rmse = 0;
        for (auto& s : window_) {
            double e = s.phase - eval_sin(A, w, phi, B, s.t - t_ref);//实测相位减去预测相位得到误差
            rmse += e * e;//累加误差平方
        }
        rmse = std::sqrt(rmse / window_.size());//看平均每个样本偏了多少弧度

        if (rmse < best_rmse) {
            best_rmse = rmse; bA = A; bw = w; bphi = phi; bB = B;//误差小就更新这些值
        }
    }

    if (best_rmse > RMSE_MAX) return false;

    A_ = bA; w_ = bw; phi_ = bphi; B_ = bB;
    t_ref_ = t_ref; rmse_ = best_rmse;//全部更新
    return true;
}

// 预测
bool RuneTracker::predict(double t_now, double t_delay, double& out) const //当前时间，延迟时间，输出
{
    if (!fit_valid_) return false;
    out = eval_sin(A_, w_, phi_, B_, t_now + t_delay - t_ref_);
    return true;
}




/*
RuneTracker tracker;
// PnP
std::vector<cv::Point3f> three_pts;//解析三维坐标
for (int i = 0; i < 5; ++i) {
    three_pts.push_back({
        (float)(R_arm * std::cos(angles[i])),//R_arm还未定义为能量机关半径
        (float)(R_arm * std::sin(angles[i])),
        0.0f
    });
}

cv::Mat rvec, tvec;
if (!cv::solvePnP(three_pts, light_centers, K, dist, rvec, tvec)) {//还未引入相机内参
    std::cout << "PnP failed\n";
    continue;
}

cv::Mat R;
cv::Rodrigues(rvec, R);//把旋转向量变为旋转矩阵

cv::Point3f cam_enr_cen((float)tvec.at<double>(0),
              (float)tvec.at<double>(1),
              (float)tvec.at<double>(2));//拿出能量机关中心在相机坐标系下的中心位置（tvec 里是 double，Point3f 用 float）

cv::Point3f u((float)R.at<double>(0,0), (float)R.at<double>(1,0), (float)R.at<double>(2,0));//分别提取出旋转矩阵的第0列和第1列用于算点
cv::Point3f v((float)R.at<double>(0,1), (float)R.at<double>(1,1), (float)R.at<double>(2,1));

std::cout << "cam_enr_cen = (" << cam_enr_cen.x << ", " << cam_enr_cen.y << ", " << cam_enr_cen.z << ")\n";

// 预测
double t_now = cv::getTickCount() / cv::getTickFrequency();//看当前时刻的秒数
tracker.update(angles, t_now);

double theta_pred;
if (tracker.predict(t_now, t_delay, theta_pred)) {
    cv::Point3f P_pred(
        cam_enr_cen.x + (float)(R_arm * (std::cos(theta_pred) * u.x + std::sin(theta_pred) * v.x)),
        cam_enr_cen.y + (float)(R_arm * (std::cos(theta_pred) * u.y + std::sin(theta_pred) * v.y)),
        cam_enr_cen.z + (float)(R_arm * (std::cos(theta_pred) * u.z + std::sin(theta_pred) * v.z))
    );
}/*
    double yaw   = std::atan2(P_pred.x, P_pred.z);
    double pitch = std::atan2(-P_pred.y, std::sqrt(P_pred.x*P_pred.x + P_pred.z*P_pred.z));

    std::cout << "P_pred = (" << P_pred.x << ", " << P_pred.y << ", " << P_pred.z << ")\n";
    std::cout << "yaw = " << yaw * 180 / CV_PI << "°, pitch = " << pitch * 180 / CV_PI << "°\n";
}

*/

    

