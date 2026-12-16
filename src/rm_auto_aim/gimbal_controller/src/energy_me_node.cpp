#include "gimbal_controller/energy_me_node.hpp"

RuneVisionNode::RuneVisionNode() : Node("rune_vision_node")
{
    // 1. 发布者
    yaw_pitch_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "rune_gimbal_target", 10);

    // 2. TF2 buffer + listener
    tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());//存变换的仓库，lookupTransform 是它的成员
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);//订阅 /tf、/tf_static，把收到的变换塞进 buffer，构造后自动跑
    static_bc_   = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);//发 /tf_static，锁存，晚启动节点也能收到，构造函数发一次外参
    dyn_bc_      = std::make_shared<tf2_ros::TransformBroadcaster>(this);//发 /tf，不锁存，每帧发动态变换（当前没用）

    publish_static_candg();//发静态外参发布了调用一次坐标系才管用

    timer_ = this->create_wall_timer(std::chrono::milliseconds(10), std::bind(&RuneVisionNode::vision_loop, this));
}

    void RuneVisionNode::publish_static_candg()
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



bool RuneVisionNode::transform_point(const cv::Point3f& P_cam,
                                     cv::Point3f& P_gimbal,
                                     double stamp_sec)//转换不同的坐标系下的位置
{
    // 1. 构造相机系下的 PointStamped
    geometry_msgs::msg::PointStamped in;
    in.header.frame_id = "camera_link";
    in.header.stamp    = rclcpp::Time(
        static_cast<int64_t>(stamp_sec * 1e9));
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

yaw_pitch find_s_yp(){




    
}

void RuneVisionNode::vision_loop()//定时器回调函数
{
    cv::Mat frame;
    cap_ >> frame;
    if (frame.empty()) return;

    double t_now = this->get_clock()->now().seconds();

    // ===== 此处调用纯逻辑：检测 + PnP + 正弦预测 + 组合 =====
    // 让 RuneVision 返回相机系 3D 预测点 P_cam
    // （接口由 RuneVision 定义，这里只占位）
    cv::Point3f P_cam;
    // if (!vision_->process_to_cam(frame, team_, t_now, P_cam)) return;

    // ===== TF2 转换：相机系 → 云台系 =====
    cv::Point3f P_gimbal;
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