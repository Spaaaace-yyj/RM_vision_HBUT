#include "gimbal_controller/energy_me_node.hpp"

EnVisionNode::EnVisionNode() : Node("rune_vision_node")
{
    param p;
    // 从 YAML 读取参数，提供默认值兜底
    p.v0 = this->declare_parameter<double>("rk4.v0", 15.0); // 可以直接用原版的弹速，或者单独配
    p.g = this->declare_parameter<double>("rk4.g", 9.81);
    p.mass = this->declare_parameter<double>("rk4.mass", 0.003);
    p.radius = this->declare_parameter<double>("rk4.radius", 0.008);
    p.rho = this->declare_parameter<double>("rk4.rho", 1.205);
    p.cd = this->declare_parameter<double>("rk4.cd", 0.4);
    p.max_iter = this->declare_parameter<int>("rk4.max_iter", 20);
    p.pitch_min = this->declare_parameter<double>("rk4.pitch_min", -0.35);
    p.pitch_max = this->declare_parameter<double>("rk4.pitch_max", 0.35);
    //加入延迟时间
    shoot_delay_ = declare_parameter("shoot_delay", 0.4);         // 发弹延迟 0.4s
    shoot_delay_spin_ = declare_parameter("shoot_delay_spin_", 0.2); // 旋转补偿延迟
    gimbal_delay_ = declare_parameter("gimbal_delay", 0.1);       // 云台响应延迟
    
    rk4_energy_ = std::make_shared<BallisticSolver>(p);

    //订阅下位机
    gimbal_feed_sub_ = this->create_subscription<auto_aim_interfaces::msg::GimbalFeed>("/gimbal_feed", rclcpp::SensorDataQoS(),[this](const auto& msg) {
        gimbal_yaw_   = msg->yaw;
        gimbal_pitch_ = msg->pitch;
    });
    // 1. 发布者
    yaw_pitch_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "rune_gimbal_target", 10);

    // 2. TF2 buffer + listener
    tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());//存变换的仓库，lookupTransform 是它的成员
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);//订阅 /tf、/tf_static，把收到的变换塞进 buffer，构造后自动跑
    static_bc_   = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);//发 /tf_static，锁存，晚启动节点也能收到，构造函数发一次外参
    dyn_bc_      = std::make_shared<tf2_ros::TransformBroadcaster>(this);//发 /tf，不锁存，每帧发动态变换

    publish_static_cam_gim();//发静态外参发布了调用一次坐标系才管用
    
    cap.open(0); 
    timer_ = this->create_wall_timer(std::chrono::milliseconds(10), std::bind(&EnVisionNode::vision_logic, this));
}

    void EnVisionNode::publish_static_cam_gim()
{
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp    = this->get_clock()->now();
    t.header.frame_id = "gimbal_link";     // 父：云台
    t.child_frame_id  = "camera_link";     // 子：相机

    // 外参平移（米）——从标定配置读，先填 0
    t.transform.translation.x = 0.0;
    t.transform.translation.y = 0.0;
    t.transform.translation.z = 0.0;

    // 外参旋转（四元数）——单位四元数 = 无旋转
    t.transform.rotation.x = 0.0;
    t.transform.rotation.y = 0.0;
    t.transform.rotation.z = 0.0;
    t.transform.rotation.w = 1.0;

    static_bc_->sendTransform(t);
}

void EnVisionNode::publish_dynamic_gim_base()
{
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp    = this->get_clock()->now();
    t.header.frame_id = "base_link";      // 父：车体
    t.child_frame_id  = "gimbal_link";    // 子：云台

    // 平移（米）——云台旋转中心相对车体中心的位置
    // 先填 0（假设重合），实车量一下填进去
    t.transform.translation.x = 0.0;
    t.transform.translation.y = 0.0;
    t.transform.translation.z = 0.0;

    // 旋转——云台当前角度转成四元数
    // q.setRPY(roll, pitch, yaw) 对应 R_z(yaw)·R_y(pitch)·R_x(roll)
    // 云台结构"先 yaw 后 pitch"，roll 填 0
    tf2::Quaternion q;
    q.setRPY(0.0, gimbal_pitch_, gimbal_yaw_);

    t.transform.rotation.x = q.x();
    t.transform.rotation.y = q.y();
    t.transform.rotation.z = q.z();
    t.transform.rotation.w = q.w();

    dyn_bc_->sendTransform(t);
}



bool EnVisionNode::transform_cam_gim(const cv::Point3f& P_cam,
                                     cv::Point3f& P_gimbal,
                                     double stamp_t)//转换不同的坐标系下的位置,最后参数为时间
{
    // 1. 构造相机系下的 PointStamped
    geometry_msgs::msg::PointStamped in;
    in.header.frame_id = "camera_link";
    in.header.stamp    = rclcpp::Time(
        static_cast<int64_t>(stamp_t * 1e9));
    in.point.x = P_cam.x;
    in.point.y = P_cam.y;
    in.point.z = P_cam.z;

    // 2. 查变换（目标=云台，源=相机）
    try {
        auto tf = tf_buffer_->lookupTransform(
            "gimbal_link", "camera_link", tf2::TimePointZero);

        // 3. 变换
        geometry_msgs::msg::PointStamped out;
        tf2::doTransform(in, out, tf);

        P_gimbal = cv::Point3f(
            (float)out.point.x,
            (float)out.point.y,
            (float)out.point.z);
        return true;
    }
    catch (const tf2::TransformException& ex) {
        RCLCPP_WARN(this->get_logger(), "TF 查询失败: %s", ex.what());
        return false;
    }
}

bool EnVisionNode::transform_gim_base(const cv::Point3f& P_gimbal,
                                      cv::Point3f& P_base,
                                      double stamp_t)
{
    // 1. 构造云台系下的 PointStamped
    geometry_msgs::msg::PointStamped in;
    in.header.frame_id = "gimbal_link";
    in.header.stamp    = rclcpp::Time(
        static_cast<int64_t>(stamp_t * 1e9));
    in.point.x = P_gimbal.x;
    in.point.y = P_gimbal.y;
    in.point.z = P_gimbal.z;

    // 2. 查变换（目标=车体，源=云台）
    try {
        auto tf = tf_buffer_->lookupTransform(
            "base_link", "gimbal_link", tf2::TimePointZero);

        // 3. 变换
        geometry_msgs::msg::PointStamped out;
        tf2::doTransform(in, out, tf);

        P_base = cv::Point3f(
            (float)out.point.x,
            (float)out.point.y,
            (float)out.point.z);
        return true;
    }
    catch (const tf2::TransformException& ex) {
        RCLCPP_WARN(this->get_logger(), "TF gimbal→base 失败: %s", ex.what());
        return false;
    }
}










void EnVisionNode::vision_logic()//定时器回调函数
{
    
    //后续改为大疆相机暂时先为调用原始电脑相机
    cv::Mat frame;
    cap >> frame;
    if (frame.empty()) return;

    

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
        return; // 数量不对直接跳过这一帧re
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

    double t_now = this->get_clock()->now().seconds();



    tracker.update(light_centers,energy_center,t_now);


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
    return;
}
publish_dynamic_gim_base();//发动态
cv::Mat R;
cv::Rodrigues(rvec, R);//把旋转向量变为旋转矩阵

cv::Point3f cam_enr_cen((float)tvec.at<double>(0),
              (float)tvec.at<double>(1),
              (float)tvec.at<double>(2));//拿出能量机关中心在相机坐标系下的中心位置（tvec 里是 double，Point3f 用 float）

cv::Point3f u((float)R.at<double>(0,0), (float)R.at<double>(1,0), (float)R.at<double>(2,0));//分别提取出旋转矩阵的第0列和第1列用于算点
cv::Point3f v((float)R.at<double>(0,1), (float)R.at<double>(1,1), (float)R.at<double>(2,1));

std::cout << "cam_enr_cen = (" << cam_enr_cen.x << ", " << cam_enr_cen.y << ", " << cam_enr_cen.z << ")\n";

// 预测
//double t_now = cv::getTickCount() / cv::getTickFrequency();//看当前时刻的秒数
cv::Point3f P_cam;//首次做坐标点转换
double theta_pred;
if (tracker.predict(t_now, t_delay, theta_pred)) {
    P_cam = cv::Point3f(
        cam_enr_cen.x + (float)(R_arm * (std::cos(theta_pred) * u.x + std::sin(theta_pred) * v.x)),
        cam_enr_cen.y + (float)(R_arm * (std::cos(theta_pred) * u.y + std::sin(theta_pred) * v.y)),
        cam_enr_cen.z + (float)(R_arm * (std::cos(theta_pred) * u.z + std::sin(theta_pred) * v.z))
    );
}
    cv::Point3f P_gimbal;
    if(!transform_cam_gim(P_cam,P_gimbal,t_now))return;
    cv::Point3f P_base;
    if(!transform_gim_base(P_gimbal,P_base,t_now))return;

    double muzzle_offset = 0.48;//调用RK4再算误差时间

    double real_gun_x = muzzle_offset * cos(gimbal_pitch_) * cos(gimbal_yaw_);
    double real_gun_y = muzzle_offset * cos(gimbal_pitch_) * sin(gimbal_yaw_);
    double real_gun_z = muzzle_offset * sin(gimbal_pitch_);

    AimResult time_calc = rk4_energy_->solve(real_gun_x, real_gun_y, real_gun_z, P_base.x, P_base.y, P_base.z);
    double real_fly_time;
    if (time_calc.converged) {
        real_fly_time = time_calc.fly_time; 
    } else {
        real_fly_time = std::sqrt(P_base.x * P_base.x + P_base.y * P_base.y) / p.v0 ;//没收敛用直线时间兜底
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "RK4 算时间失败，退回粗略时间");
    }

cv::Point3f P_cam_update;//首次做坐标点转换
double theta_pred_update;
double delay_all = real_fly_time + shoot_delay + shoot_delay_spin_ + gimbal_delay_//加上所有延迟时间预测接下来的位置
if (tracker.predict(t_now, delay_all, theta_pred_update)) {
    P_cam_update = cv::Point3f(
        cam_enr_cen.x + (float)(R_arm * (std::cos(theta_pred_update) * u.x + std::sin(theta_pred_update) * v.x)),
        cam_enr_cen.y + (float)(R_arm * (std::cos(theta_pred_update) * u.y + std::sin(theta_pred_update) * v.y)),
        cam_enr_cen.z + (float)(R_arm * (std::cos(theta_pred_update) * u.z + std::sin(theta_pred_update) * v.z))
    );
}
    cv::Point3f P_gimbal_update;
    if(!transform_cam_gim(P_cam_update,P_gimbal_update,t_now))return;
    cv::Point3f P_base_update;
    if(!transform_gim_base(P_gimbal_update,P_base_update,t_now))return;
    //第二次调用RK4得到新目标坐标
    double send_pitch;
    double send_yaw;
    AimResult ret = rk4_energy_->solve(real_gun_x, real_gun_y, real_gun_z, P_base_update.x, P_base_update.y, P_base_update.z);
    
        if (ret.converged) {
            send_pitch = ret.pitch;
            send_yaw = -ret.yaw; 
        } else {
            send_pitch = atan2(P_base_update.z, sqrt(P_base_update.x*P_base_update.x + P_base_update.y*P_base_update.y));//不收敛用直线瞄准兜底
            send_yaw = send_yaw = -atan2(P_base_update.y, P_base_update.x);;
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "RK4 算发射角失败，退回直线瞄准");
        }
    








    /*

    // ===== 此处调用纯逻辑：检测 + PnP + 正弦预测 + 组合 =====
    // 让 RuneVision 返回相机系 3D 预测点 P_cam
    // （接口由 RuneVision 定义，这里只占位）
    cv::Point3f P_cam;
    // if (!vision_->process_to_cam(frame, team_, t_now, P_cam)) return;

    // ===== TF2 转换：相机系 → 云台系 =====
    
    if (!transform_point(P_cam, P_gimbal, t_now))
        return;

    // ===== 云台系下算 yaw / pitch =====
    double yaw = std::atan2(P_gimbal.x, P_gimbal.z);
    double pitch = std::atan2(-P_gimbal.y,
                              std::sqrt(P_gimbal.x * P_gimbal.x +
                                        P_gimbal.z * P_gimbal.z));

    // ===== 发布 =====
    std_msgs::msg::Float64MultiArray msg;
    msg.data = {yaw, pitch};
    yaw_pitch_pub_->publish(msg);
/*
    // ===== 可选：发动态变换（云台 → 车体） =====
    // 只有当云台在转、需要让其他节点知道"云台当前朝向"时才发
    // 如果云台控制节点自己处理，这里可以删掉
    /*
    geometry_msgs::msg::TransformStamped td;
    td.header.stamp    = this->get_clock()->now();
    td.header.frame_id = "base_link";
    td.child_frame_id  = "gimbal_link";
    // 用云台当前编码器角度填 translation / rotation
    td.transform.rotation.w = 1.0;
    dyn_bc_->sendTransform(td);
    */
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<EnVisionNode>());
    rclcpp::shutdown();
    return 0;
}