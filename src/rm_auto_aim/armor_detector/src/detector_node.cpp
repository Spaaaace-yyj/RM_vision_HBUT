// Copyright 2022 Chen Jun
// Licensed under the MIT License.

#include <cv_bridge/cv_bridge.h>
#include <rmw/qos_profiles.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/convert.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/qos.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// STD
#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "armor_detector/armor.hpp"
#include "armor_detector/detector_node.hpp"
#include "armor_detector/outpost_detector.hpp"

namespace rm_auto_aim
{
    ArmorDetectorNode::ArmorDetectorNode(const rclcpp::NodeOptions& options)
        : Node("armor_detector", options)
    {
        RCLCPP_INFO(this->get_logger(), "Starting DetectorNode!");

        // Detector
        detector_ = initDetector();

        // 前哨站检测器：三块不同高度装甲板绕同一竖直轴旋转（圆心投影重合）。
        // 复用普通检测的预处理与灯条提取，只把"灯条配对"改成不限颜色，
        // 结果统一标记为 outpost。由 outpost_mode 参数使能。
        outpost_mode_ = this->declare_parameter("outpost_mode", false);
        {
            // 常驻创建：运行中切换模式（跟仿真器靶标开关）时不必重建节点。
            // 前哨站使用一套独立的检测参数（outpost.* 前缀），与四板靶标的
            // binary_thres / armor.* 完全隔离 —— 两者的灯条宽度、板间距、
            // 板面倾角差别很大，共用一套参数必然有一方失效。
            // 默认值即前哨站的标定值（仿真 4 m、三块板 120° 排布实测）。
            outpost_detector_ = std::make_unique<OutpostDetector>(
                static_cast<int>(this->declare_parameter("outpost.binary_thres", 60)),
                // 前哨站不区分蓝红；OutpostDetector 内部配对时不检查颜色，此值仅占位
                -1,
                Detector::LightParams{
                    .min_ratio = this->declare_parameter("outpost.light.min_ratio", 0.05),
                    .max_ratio = this->declare_parameter("outpost.light.max_ratio", 1.0),
                    .max_angle = this->declare_parameter("outpost.light.max_angle", 40.0)},
                Detector::ArmorParams{
                    .min_light_ratio = this->declare_parameter("outpost.armor.min_light_ratio", 0.70),
                    .min_small_center_distance = this->declare_parameter("outpost.armor.min_small_center_distance", 0.2),
                    .max_small_center_distance = this->declare_parameter("outpost.armor.max_small_center_distance", 2.0),
                    .min_large_center_distance = this->declare_parameter("outpost.armor.min_large_center_distance", 3.2),
                    .max_large_center_distance = this->declare_parameter("outpost.armor.max_large_center_distance", 5.0),
                    .max_angle = this->declare_parameter("outpost.armor.max_angle", 75.0)});
        }
        if (outpost_mode_) {
            RCLCPP_INFO(this->get_logger(), "前哨站检测模式已启用（outpost_mode=true）");
        }

        // ===== 2027 新装甲板（点阵屏）检测器 =====
        // new_armor_mode 默认 false；仿真里勾选 NEW ARMOR 时由 /sim/new_armor_enabled 自动切换。
        new_armor_mode_ = this->declare_parameter("new_armor_mode", false);
        new_armor_width_mm_ = this->declare_parameter("new_armor.width_mm", 112.4);
        new_armor_height_mm_ = this->declare_parameter("new_armor.height_mm", 99.6);
        new_armor_detector_ = initNewArmorDetector();
        if (new_armor_mode_) {
            outpost_mode_ = false;
            RCLCPP_INFO(this->get_logger(), "新装甲检测模式已启用（new_armor_mode=true）");
        }

        // ===== 跟随仿真器的靶标开关 =====
        // 仿真器在 ARMOR / OUTPOST 面板勾选 Enabled 时会发布这两个话题（transient local，
        // 后启动的节点也能收到当前值）。规则：只勾一个时自动切到对应模式；两个都勾或都不勾
        // 则保持当前模式不变，避免检测器跑出与场景不一致的结果。
        sim_armor_enabled_ = !outpost_mode_ && !new_armor_mode_;
        sim_outpost_enabled_ = outpost_mode_;
        sim_new_armor_enabled_ = new_armor_mode_;
        {
            const auto sim_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
            sim_armor_sub_ = this->create_subscription<std_msgs::msg::Bool>(
                "/sim/armor_enabled", sim_qos,
                [this](const std_msgs::msg::Bool::SharedPtr msg) {
                    sim_armor_enabled_ = msg->data;
                    applyTargetMode(sim_armor_enabled_, sim_outpost_enabled_, sim_new_armor_enabled_);
                });
            sim_outpost_sub_ = this->create_subscription<std_msgs::msg::Bool>(
                "/sim/outpost_enabled", sim_qos,
                [this](const std_msgs::msg::Bool::SharedPtr msg) {
                    sim_outpost_enabled_ = msg->data;
                    applyTargetMode(sim_armor_enabled_, sim_outpost_enabled_, sim_new_armor_enabled_);
                });
            // 新装甲独立开关：/sim/armor_enabled = 旧四板 || 新四板，只有这个能区分新旧。
            sim_new_armor_sub_ = this->create_subscription<std_msgs::msg::Bool>(
                "/sim/new_armor_enabled", sim_qos,
                [this](const std_msgs::msg::Bool::SharedPtr msg) {
                    sim_new_armor_enabled_ = msg->data;
                    applyTargetMode(sim_armor_enabled_, sim_outpost_enabled_, sim_new_armor_enabled_);
                });
        }
        // 也允许运行中 ros2 param set /armor_detector outpost_mode true 手动切
        param_callback_handle_ = this->add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter> & params) {
                rcl_interfaces::msg::SetParametersResult result;
                result.successful = true;
                for (const auto & p : params) {
                    if (p.get_name() == "outpost_mode") {
                        const bool want = p.as_bool();
                        if (want == outpost_mode_ && !(want && new_armor_mode_)) continue;
                        outpost_mode_ = want;
                        if (want) new_armor_mode_ = false;
                        RCLCPP_INFO(this->get_logger(), "检测模式手动切换为 %s",
                                    want ? "OUTPOST" : (new_armor_mode_ ? "NEW_ARMOR" : "ARMOR"));
                    } else if (p.get_name() == "new_armor_mode") {
                        const bool want = p.as_bool();
                        if (want == new_armor_mode_) continue;
                        new_armor_mode_ = want;
                        if (want) outpost_mode_ = false;
                        if (want) ensureResultImagePublisher();
                        RCLCPP_INFO(this->get_logger(), "检测模式手动切换为 %s",
                                    want ? "NEW_ARMOR" : (outpost_mode_ ? "OUTPOST" : "ARMOR"));
                    }
                }
                return result;
            });

        // Armors Publisher
        armors_pub_ = this->create_publisher<auto_aim_interfaces::msg::Armors>(
            "/detector/armors", rclcpp::SensorDataQoS());

        // Visualization Marker Publisher
        // See http://wiki.ros.org/rviz/DisplayTypes/Marker
        armor_marker_.ns = "armors";
        armor_marker_.action = visualization_msgs::msg::Marker::ADD;
        armor_marker_.type = visualization_msgs::msg::Marker::CUBE;
        armor_marker_.scale.x = 0.05;
        armor_marker_.scale.z = 0.125;
        armor_marker_.color.a = 1.0;
        armor_marker_.color.g = 0.5;
        armor_marker_.color.b = 1.0;
        armor_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);

        text_marker_.ns = "classification";
        text_marker_.action = visualization_msgs::msg::Marker::ADD;
        text_marker_.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        text_marker_.scale.z = 0.1;
        text_marker_.color.a = 1.0;
        text_marker_.color.r = 1.0;
        text_marker_.color.g = 1.0;
        text_marker_.color.b = 1.0;
        text_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);

        marker_pub_ =
            this->create_publisher<visualization_msgs::msg::MarkerArray>("/detector/marker", 10);

        // Debug Publishers
        debug_ = this->declare_parameter("debug", false);
        if (debug_)
        {
            createDebugPublishers();
        }

        // Debug param change moniter
        debug_param_sub_ = std::make_shared<rclcpp::ParameterEventHandler>(this);
        debug_cb_handle_ =
            debug_param_sub_->add_parameter_callback("debug", [this](const rclcpp::Parameter& p)
            {
                debug_ = p.as_bool();
                debug_ ? createDebugPublishers() : destroyDebugPublishers();
            });

        //tf
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // 图像来源：默认还是订阅 /image_raw（视频回放、分进程都能用）
        // use_embedded_camera:=true 时改为本节点直接调相机 SDK，跳过 ROS 话题
        use_embedded_camera_ = this->declare_parameter("use_embedded_camera", false);
        if (use_embedded_camera_)
        {
            // 没有 mv_camera 发 /camera_info，内参由 initEmbeddedCamera 自己加载
            initEmbeddedCamera();
        }
        else
        {
            cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
                "/camera_info", rclcpp::SensorDataQoS(),
                [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info)
                {
                    cam_center_ = cv::Point2f(camera_info->k[2], camera_info->k[5]);
                    cam_info_ = std::make_shared<sensor_msgs::msg::CameraInfo>(*camera_info);
                    pnp_solver_ = makePnPSolver(camera_info->k, camera_info->d);
                    cam_info_sub_.reset();
                });

            std::string transport_ = this->declare_parameter("subscribe_compressed", false) ? "compressed" : "raw";
            img_sub_ = std::make_shared<image_transport::Subscriber>(image_transport::create_subscription(
                this, "/image_raw", std::bind(&ArmorDetectorNode::imageCallback, this, std::placeholders::_1),
                transport_, rmw_qos_profile_sensor_data));
        }

        // 用opencv录制视频,图像类型为rgb8
        is_record_ = this->declare_parameter("is_record", false);
        if (is_record_)
        {
            std::string save_video_path = this->declare_parameter("save_video_path", "armor.avi");
            int save_video_fps = this->declare_parameter("save_video_fps", 30);
            int save_video_width = this->declare_parameter("save_video_width", 640);
            int save_video_height = this->declare_parameter("save_video_height", 480);
            video_writer_.open(
                save_video_path, cv::VideoWriter::fourcc('P', 'I', 'M', '1'), save_video_fps,
                cv::Size(save_video_width, save_video_height), true);
        }
    }

    ArmorDetectorNode::~ArmorDetectorNode()
    {
#ifdef ARMOR_DETECTOR_WITH_CAMERA
        // 先停采集线程，再释放相机句柄
        camera_running_ = false;
        if (capture_thread_.joinable())
        {
            capture_thread_.join();
        }
        if (h_camera_ >= 0)
        {
            CameraUnInit(h_camera_);
            h_camera_ = -1;
        }
#endif
    }

    void ArmorDetectorNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg)
    {
        if (debug_)
        {
            static int fps = 0;
            static auto start_time = this->now();
            if (this->now() - start_time >= rclcpp::Duration::from_seconds(1.0))
            {
                RCLCPP_INFO(rclcpp::get_logger("armor_detector"), "ArmorDetector FPS: %d", fps);
                fps = 0;
                start_time = this->now();
            }
            fps++;
        }
        //装甲板识别
        auto armors = detectArmors(img_msg);

        if (pnp_solver_ != nullptr)
        {
            armors_msg_.header = armor_marker_.header = text_marker_.header = img_msg->header;
            //todo:要把时间改回图像时间，使用系统时间仅供调试
            // armors_msg_.header.stamp = armor_marker_.header.stamp = text_marker_.header.stamp = this->get_clock()->now();
            armors_msg_.armors.clear();
            marker_array_.markers.clear();
            armor_marker_.id = 0;
            text_marker_.id = 0;

            auto_aim_interfaces::msg::Armor armor_msg;
            for (auto& armor : armors)
            {
                cv::Mat rvec, tvec;
                //todo:要把时间改回图像时间，使用系统时间仅供调试，记得改回来！
                bool success = pnp_solver_->solvePnP(armor, rvec, tvec, img_msg->header.stamp);
                // 前哨站：对装甲板绕竖直轴的朝向做一维优化。
                //
                // 直接取 PnP 的四元数不行。一块一百三十五毫米的板在四米外只有二十几个
                // 像素，平面位姿的两个解几乎一样好，OpenCV 会在两者之间乱跳，实测朝向
                // 值集中在 0.9 和 2.4 两个簇，折算出来只有零点一二弧度每秒，而真值二点五。
                //
                // 这里用两条灯条的四个端点做重投影误差，只优化一个角度。板绕竖直轴转
                // 会改变两条灯条在图像里的横向间距，这个变化是系统性的，不受位姿歧义影响。
                // 参考实现用的是 ceres 优化同一件事，这里用一维搜索代替，效果等价。
                if (outpost_mode_ && success) {
                    cv::Mat Rcal;
                    cv::Rodrigues(rvec, Rcal);
                    const cv::Mat Rinv = Rcal.t();
                    const cv::Vec3d ncal = Rcal.col(2);
                    const double * tp = tvec.ptr<double>();
                    const cv::Vec3d tcal(tp[0], tp[1], tp[2]);
                    auto back = [&](cv::Point2f p, cv::Point3d & out) {
                        std::vector<cv::Point2f> src{p}, dst;
                        cv::undistortPoints(
                            src, dst, pnp_solver_->cameraMatrix(),
                            pnp_solver_->distCoeffs());
                        const cv::Vec3d r(dst[0].x, dst[0].y, 1.0);
                        const double den = ncal.dot(r);
                        if (std::abs(den) < 1e-6) return false;
                        const cv::Vec3d P = (ncal.dot(tcal) / den) * r;
                        const cv::Vec3d d = P - tcal;
                        // 逐元素展开。Mat::dot 要求两个操作数尺寸一致，
                        // 行向量和 Vec3d 混用会抛 dot 断言，之前就是这么崩的。
                        const double * r0 = Rinv.ptr<double>(0);
                        const double * r1 = Rinv.ptr<double>(1);
                        const double * r2 = Rinv.ptr<double>(2);
                        out = cv::Point3d(
                            r0[0] * d[0] + r0[1] * d[1] + r0[2] * d[2],
                            r1[0] * d[0] + r1[1] * d[1] + r1[2] * d[2],
                            r2[0] * d[0] + r2[1] * d[1] + r2[2] * d[2]);
                        return true;
                    };
                    cv::Point3d lt, rt, lb, rb;
                    if (back(armor.left_light.top, lt) && back(armor.right_light.top, rt) &&
                      back(armor.left_light.bottom, lb) && back(armor.right_light.bottom, rb))
                    {
                        fprintf(
                            stderr, "[cal] LT=(%.3f,%.3f) RT=(%.3f,%.3f) LB=(%.3f,%.3f) RB=(%.3f,%.3f)\n",
                            lt.x, lt.y, rt.x, rt.y, lb.x, lb.y, rb.x, rb.y);
                    }
                }

                if (outpost_mode_ && success) {
                    // 三维点按反投影标定的实测值定义。实测结果：灯条的轴向是 x，
                    // 两条灯的间隔在 y，和最初假设正好对调。原来写成 间距在 x、长度在 y，
                    // 导致重投影误差二十八像素、优化只降百分之九、朝向测不准。
                    const float kBarHalf = 0.082f;  // 灯条轴向半长，实测零点一六四的一半
                    const float kBarSep = 0.064f;   // 灯条到中心的横向距离，实测约零点一三的一半
                    const std::vector<cv::Point3f> obj_pts = {
                        cv::Point3f(-kBarHalf, kBarSep, 0), cv::Point3f(-kBarHalf, -kBarSep, 0),
                        cv::Point3f(kBarHalf, -kBarSep, 0), cv::Point3f(kBarHalf, kBarSep, 0)};
                    // 对象点里 y 轴朝上，图像 y 轴朝下，所以负 y 对应灯条的上端。
                    // 之前把上端对应到了 bottom，四个点全错位，重投影误差降不下来。
                    const std::vector<cv::Point2f> img_pts = {
                        armor.left_light.top, armor.right_light.top,
                        armor.right_light.bottom, armor.left_light.bottom};

                    cv::Mat R0;
                    cv::Rodrigues(rvec, R0);
                    auto reproj_err = [&](double t, cv::Mat & rvec_out) {
                        const double c = std::cos(t), s = std::sin(t);
                        cv::Mat Ry = (cv::Mat_<double>(3, 3) << c, 0, s, 0, 1, 0, -s, 0, c);
                        cv::Mat R = R0 * Ry;
                        cv::Rodrigues(R, rvec_out);
                        std::vector<cv::Point2f> proj;
                        cv::projectPoints(
                            obj_pts, rvec_out, tvec, pnp_solver_->cameraMatrix(),
                            pnp_solver_->distCoeffs(), proj);
                        double e = 0.0;
                        for (std::size_t i = 0; i < proj.size(); ++i) {
                            const cv::Point2f d = proj[i] - img_pts[i];
                            e += d.x * d.x + d.y * d.y;
                        }
                        return e;
                    };

                    double best_t = 0.0, best_e = 1e18;
                    cv::Mat best_rvec = rvec.clone();
                    for (double t = -M_PI; t <= M_PI; t += 0.05) {  // 粗搜，覆盖整圈
                        cv::Mat rv;
                        const double e = reproj_err(t, rv);
                        if (e < best_e) { best_e = e; best_t = t; best_rvec = rv; }
                    }
                    for (double t = best_t - 0.03; t <= best_t + 0.03; t += 0.005) {  // 细搜
                        cv::Mat rv;
                        const double e = reproj_err(t, rv);
                        if (e < best_e) { best_e = e; best_t = t; best_rvec = rv; }
                    }
                    // 验证用：打印优化偏移量、优化前后的重投影误差、和上一帧的差
                    static double last_t = 1e9;
                    cv::Mat tmp_rv;
                    const double e_before = reproj_err(0.0, tmp_rv);
                    if (last_t < 1e8) {
                        fprintf(
                            stderr, "[ori] t=%+.3f dt=%+.4f err0=%.2f err1=%.2f\n",
                            best_t, best_t - last_t, e_before, best_e);
                    }
                    last_t = best_t;
                    rvec = best_rvec;
                }

                // bool success = pnp_solver_->solvePnP(armor, rvec, tvec, this->get_clock()->now());
                if (success)
                {
                    // Fill basic info
                    armor_msg.type = ARMOR_TYPE_STR[static_cast<int>(armor.type)];
                    armor_msg.number = armor.number;
                    // 2027 新装甲板标识：新装甲 number 可能为空/误读，tracker 据此改走几何匹配。
                    armor_msg.new_armor = armor.is_new_armor;

                    // Fill pose
                    armor_msg.pose.position.x = tvec.at<double>(0);
                    armor_msg.pose.position.y = tvec.at<double>(1);
                    armor_msg.pose.position.z = tvec.at<double>(2);
                    //debug
                    armor_msg.yaw_raw = armor.yaw_raw;
                    armor_msg.yaw_best = armor.best_yaw;
                    // rvec to 3x3 rotation matrix
                    cv::Mat rotation_matrix;
                    cv::Rodrigues(rvec, rotation_matrix);
                    // rotation matrix to quaternion
                    tf2::Matrix3x3 tf2_rotation_matrix(
                        rotation_matrix.at<double>(0, 0), rotation_matrix.at<double>(0, 1),
                        rotation_matrix.at<double>(0, 2), rotation_matrix.at<double>(1, 0),
                        rotation_matrix.at<double>(1, 1), rotation_matrix.at<double>(1, 2),
                        rotation_matrix.at<double>(2, 0), rotation_matrix.at<double>(2, 1),
                        rotation_matrix.at<double>(2, 2));
                    tf2::Quaternion tf2_q;
                    tf2_rotation_matrix.getRotation(tf2_q);
                    armor_msg.pose.orientation = tf2::toMsg(tf2_q);

                    // Fill the distance to image center
                    armor_msg.distance_to_image_center = pnp_solver_->calculateDistanceToCenter(armor.center);

                    // Fill the markers
                    armor_marker_.id++;
                    armor_marker_.scale.y = armor.type == ArmorType::SMALL ? 0.135 : 0.23;
                    armor_marker_.pose = armor_msg.pose;
                    text_marker_.id++;
                    text_marker_.pose.position = armor_msg.pose.position;
                    text_marker_.pose.position.y -= 0.1;
                    text_marker_.text = armor.classfication_result;
                    armors_msg_.armors.emplace_back(armor_msg);
                    marker_array_.markers.emplace_back(armor_marker_);
                    marker_array_.markers.emplace_back(text_marker_);
                }
                else
                {
                    RCLCPP_WARN(this->get_logger(), "PnP failed!");
                }
            }

            // Publishing detected armors
            armors_pub_->publish(armors_msg_);

            // Publishing marker
            publishMarkers();
        }
    }

    // ===== 内嵌相机模式：初始化 MindVision SDK =====
    void ArmorDetectorNode::initEmbeddedCamera()
    {
#ifdef ARMOR_DETECTOR_WITH_CAMERA
        CameraSdkInit(1);

        int counts = 1;
        tSdkCameraDevInfo dev_info;
        if (CameraEnumerateDevice(&dev_info, &counts) != CAMERA_STATUS_SUCCESS || counts == 0)
        {
            RCLCPP_ERROR(this->get_logger(), "use_embedded_camera:=true 但没找到相机，收不到图");
            return;
        }
        if (CameraInit(&dev_info, -1, -1, &h_camera_) != CAMERA_STATUS_SUCCESS)
        {
            RCLCPP_ERROR(this->get_logger(), "相机初始化失败");
            h_camera_ = -1;
            return;
        }

        CameraGetCapability(h_camera_, &capability_);
        CameraSetAeState(h_camera_, false);

        // 参数名和 mv_camera_node 保持一致，可以沿用同一份 params.yaml
        double exposure_line_time = 0.0;
        CameraGetExposureLineTime(h_camera_, &exposure_line_time);
        (void)exposure_line_time;  // -Wall -Werror 下避免 unused 告警

        CameraSetExposureTime(h_camera_, this->declare_parameter("exposure_time", 5000));

        int analog_gain = 0;
        CameraGetAnalogGain(h_camera_, &analog_gain);
        CameraSetAnalogGain(h_camera_, this->declare_parameter("analog_gain", analog_gain));

        int r_gain = 1, g_gain = 1, b_gain = 1;
        CameraGetGain(h_camera_, &r_gain, &g_gain, &b_gain);
        r_gain = this->declare_parameter("rgb_gain.r", r_gain);
        g_gain = this->declare_parameter("rgb_gain.g", g_gain);
        b_gain = this->declare_parameter("rgb_gain.b", b_gain);
        CameraSetGain(h_camera_, r_gain, g_gain, b_gain);

        flip_image_ = this->declare_parameter("flip_image", false);

        CameraPlay(h_camera_);
        CameraSetIspOutFormat(h_camera_, CAMERA_MEDIA_TYPE_RGB8);

        // 内嵌模式没有 mv_camera 发 /camera_info，自己加载内参并转发给下游
        auto info_url = this->declare_parameter(
            "camera_info_url", std::string("package://bringup/config/camera_info.yaml"));
        camera_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(this, "mv_camera");
        if (camera_info_manager_->validateURL(info_url) && camera_info_manager_->loadCameraInfo(info_url))
        {
            cam_info_ = std::make_shared<sensor_msgs::msg::CameraInfo>(camera_info_manager_->getCameraInfo());
            cam_info_->header.frame_id = "camera_optical_frame";
            cam_center_ = cv::Point2f(cam_info_->k[2], cam_info_->k[5]);
            pnp_solver_ = makePnPSolver(cam_info_->k, cam_info_->d);
            cam_info_pub_ =
                this->create_publisher<sensor_msgs::msg::CameraInfo>("/camera_info", rclcpp::SensorDataQoS());
            RCLCPP_INFO(
                this->get_logger(), "内参: %s (fx=%.1f fy=%.1f cx=%.1f cy=%.1f)", info_url.c_str(),
                cam_info_->k[0], cam_info_->k[4], cam_info_->k[2], cam_info_->k[5]);
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "内参加载失败: %s，PnP 将不可用", info_url.c_str());
        }

        camera_running_ = true;
        capture_thread_ = std::thread([this]() { captureLoop(); });
        RCLCPP_INFO(
            this->get_logger(), "内嵌相机已启动：SDK 出图直接调 imageCallback，跳过 /image_raw");
#else
        RCLCPP_ERROR(this->get_logger(), "编译时未链接相机 SDK，use_embedded_camera 不可用");
#endif
    }

    // ===== 内嵌相机模式：采集线程 =====
    // 只做"取图 -> 拼成 Image 消息 -> 调原回调"，识别逻辑一行不改
    void ArmorDetectorNode::captureLoop()
    {
#ifdef ARMOR_DETECTOR_WITH_CAMERA
        // 复用同一个消息对象，避免每帧重新分配
        auto img_msg = std::make_shared<sensor_msgs::msg::Image>();
        img_msg->encoding = "rgb8";
        img_msg->is_bigendian = 0;
        img_msg->header.frame_id = "camera_optical_frame";

        while (rclcpp::ok() && camera_running_.load())
        {
            int status = CameraGetImageBuffer(h_camera_, &frame_info_, &pby_buffer_, 1000);
            if (status != CAMERA_STATUS_SUCCESS)
            {
                RCLCPP_WARN_THROTTLE(
                    this->get_logger(), *this->get_clock(), 1000,
                    "CameraGetImageBuffer failed, status = %d", status);
                continue;
            }

            const int w = frame_info_.iWidth;
            const int h = frame_info_.iHeight;
            img_msg->width = w;
            img_msg->height = h;
            img_msg->step = w * 3;
            img_msg->data.resize(static_cast<size_t>(w) * h * 3);
            img_msg->header.stamp = this->now();

            CameraImageProcess(h_camera_, pby_buffer_, img_msg->data.data(), &frame_info_);
            if (flip_image_)
            {
                CameraFlipFrameBuffer(img_msg->data.data(), &frame_info_, 3);
            }

            // 先还 buffer，检测期间不再占用内核缓冲，否则相机侧会被阻塞
            CameraReleaseImageBuffer(h_camera_, pby_buffer_);

            // 内参跟帧一起发，下游（tracker_overlay 等）照常能用
            if (cam_info_ && cam_info_pub_)
            {
                cam_info_->header.stamp = img_msg->header.stamp;
                cam_info_pub_->publish(*cam_info_);
            }

            // 直接复用原来的回调：检测 / PnP / 发布全部走原逻辑
            imageCallback(img_msg);
        }
#endif
    }

    // 跟随仿真器靶标开关：
    //   new_armor_on=true                      -> NEW_ARMOR（优先；若旧四板也开着则打日志）
    //   仅 armor_on（旧四板）                   -> ARMOR
    //   仅 outpost_on                          -> OUTPOST
    //   都不勾 / 旧四板与前哨站同时勾            -> 保持当前模式
    // 注意 /sim/armor_enabled = 旧四板 || 新四板：新装甲开启时它也一定是 true，
    // 所以必须先看 new_armor_on 再判断旧四板。
    void ArmorDetectorNode::applyTargetMode(bool armor_on, bool outpost_on, bool new_armor_on)
    {
        bool want_outpost = outpost_mode_;
        bool want_new = new_armor_mode_;
        if (new_armor_on) {
            if (armor_on) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                     "NEW ARMOR 与旧 ARMOR 同时启用，优先使用新装甲模式");
            }
            want_new = true;
            want_outpost = false;
        } else if (armor_on && !outpost_on) {
            want_new = false;
            want_outpost = false;
        } else if (outpost_on && !armor_on) {
            want_new = false;
            want_outpost = true;
        } else {
            // 都不勾或旧四板+前哨站同时勾：保持当前模式
            if (armor_on && outpost_on) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                     "ARMOR 与 OUTPOST 同时启用，检测模式保持不变（%s）",
                                     new_armor_mode_ ? "NEW_ARMOR"
                                                     : (outpost_mode_ ? "OUTPOST" : "ARMOR"));
            }
            return;
        }
        if (want_outpost == outpost_mode_ && want_new == new_armor_mode_) {
            return;
        }
        outpost_mode_ = want_outpost;
        new_armor_mode_ = want_new;
        // 同步刷新参数存储，这样 ros2 param get 看到的就是真实生效的模式
        this->set_parameter(rclcpp::Parameter("outpost_mode", want_outpost));
        this->set_parameter(rclcpp::Parameter("new_armor_mode", want_new));
        if (new_armor_mode_) {
            ensureResultImagePublisher();
        }
        RCLCPP_INFO(this->get_logger(), "检测模式已切换为 %s（跟随仿真器靶标开关）",
                    new_armor_mode_ ? "NEW_ARMOR" : (outpost_mode_ ? "OUTPOST" : "ARMOR"));
    }

    void ArmorDetectorNode::ensureResultImagePublisher()
    {
        if (!result_img_pub_) {
            result_img_pub_ = image_transport::create_publisher(this, "/detector/result_img");
        }
    }

    std::unique_ptr<NewArmorDetector> ArmorDetectorNode::initNewArmorDetector()
    {
        NewArmorDetector::Params p;
        p.response_thres = this->declare_parameter("new_armor.response_thres", p.response_thres);
        p.close_ksize = this->declare_parameter("new_armor.close_ksize", p.close_ksize);
        p.min_contour_area = this->declare_parameter("new_armor.min_contour_area", p.min_contour_area);
        p.min_side_px = this->declare_parameter("new_armor.min_side_px", p.min_side_px);
        p.max_side_px = this->declare_parameter("new_armor.max_side_px", p.max_side_px);
        p.min_aspect = this->declare_parameter("new_armor.min_aspect", p.min_aspect);
        p.max_aspect = this->declare_parameter("new_armor.max_aspect", p.max_aspect);
        p.max_candidates = this->declare_parameter("new_armor.max_candidates", p.max_candidates);
        p.edge_peak_frac = this->declare_parameter("new_armor.edge_peak_frac", p.edge_peak_frac);
        p.ring_outer_width_mm = this->declare_parameter("new_armor.ring_outer_width_mm", p.ring_outer_width_mm);
        p.ring_outer_height_mm = this->declare_parameter("new_armor.ring_outer_height_mm", p.ring_outer_height_mm);
        p.ring_scale_min = this->declare_parameter("new_armor.ring_scale_min", p.ring_scale_min);
        p.ring_scale_max = this->declare_parameter("new_armor.ring_scale_max", p.ring_scale_max);
        p.cell_radius = this->declare_parameter("new_armor.cell_radius", p.cell_radius);
        p.min_ring_peak = this->declare_parameter("new_armor.min_ring_peak", p.min_ring_peak);
        p.min_ring_coverage = this->declare_parameter("new_armor.min_ring_coverage", p.min_ring_coverage);
        p.max_interior_bright = this->declare_parameter("new_armor.max_interior_bright", p.max_interior_bright);
        p.min_interior_bright = this->declare_parameter("new_armor.min_interior_bright", p.min_interior_bright);
        p.max_interior_median_ratio = this->declare_parameter("new_armor.max_interior_median_ratio", p.max_interior_median_ratio);
        p.min_digit_score = this->declare_parameter("new_armor.min_digit_score", p.min_digit_score);
        p.min_digit_margin = this->declare_parameter("new_armor.min_digit_margin", p.min_digit_margin);
        p.min_digit_coverage = this->declare_parameter("new_armor.min_digit_coverage", p.min_digit_coverage);
        p.white_dot_thres = this->declare_parameter("new_armor.white_dot_thres", p.white_dot_thres);
        p.min_white_dots = this->declare_parameter("new_armor.min_white_dots", p.min_white_dots);
        p.outside_margin_mm = this->declare_parameter("new_armor.outside_margin_mm", p.outside_margin_mm);
        p.resp_scale_corr_x = this->declare_parameter("new_armor.resp_scale_corr_x", p.resp_scale_corr_x);
        p.resp_scale_corr_y = this->declare_parameter("new_armor.resp_scale_corr_y", p.resp_scale_corr_y);
        p.label_scale = this->declare_parameter("new_armor.label_scale", p.label_scale);
        return std::make_unique<NewArmorDetector>(p);
    }

    std::unique_ptr<PnPSolver> ArmorDetectorNode::makePnPSolver(
        const std::array<double, 9> & camera_matrix,
        const std::vector<double> & distortion_coefficients)
    {
        return std::make_unique<PnPSolver>(
            camera_matrix, distortion_coefficients, tf_buffer_, new_armor_width_mm_,
            new_armor_height_mm_);
    }

    std::unique_ptr<Detector> ArmorDetectorNode::initDetector()
    {
        rcl_interfaces::msg::ParameterDescriptor param_desc;
        param_desc.integer_range.resize(1);
        param_desc.integer_range[0].step = 1;
        param_desc.integer_range[0].from_value = 0;
        param_desc.integer_range[0].to_value = 255;
        int binary_thres = declare_parameter("binary_thres", 160, param_desc);

        param_desc.description = "0-BLUE, 1-RED";
        param_desc.integer_range[0].from_value = 0;
        param_desc.integer_range[0].to_value = 1;
        auto detect_color = declare_parameter("detect_color", RED, param_desc);

        Detector::LightParams l_params = {
            .min_ratio = declare_parameter("light.min_ratio", 0.1),
            .max_ratio = declare_parameter("light.max_ratio", 0.4),
            .max_angle = declare_parameter("light.max_angle", 40.0)
        };

        Detector::ArmorParams a_params = {
            .min_light_ratio = declare_parameter("armor.min_light_ratio", 0.7),
            .min_small_center_distance = declare_parameter("armor.min_small_center_distance", 0.8),
            .max_small_center_distance = declare_parameter("armor.max_small_center_distance", 3.2),
            .min_large_center_distance = declare_parameter("armor.min_large_center_distance", 3.2),
            .max_large_center_distance = declare_parameter("armor.max_large_center_distance", 5.0),
            .max_angle = declare_parameter("armor.max_angle", 35.0)
        };

        auto detector = std::make_unique<Detector>(binary_thres, detect_color, l_params, a_params);

        // Init classifier
        auto pkg_path = ament_index_cpp::get_package_share_directory("armor_detector");
        auto model_path = pkg_path + "/model/mlp.onnx";
        auto label_path = pkg_path + "/model/label.txt";
        double threshold = this->declare_parameter("classifier_threshold", 0.7);
        std::vector<std::string> ignore_classes =
            this->declare_parameter("ignore_classes", std::vector<std::string>{"negative"});
        detector->classifier =
            std::make_unique<NumberClassifier>(model_path, label_path, threshold, ignore_classes);

        return detector;
    }

    std::vector<Armor> ArmorDetectorNode::detectArmors(
        const sensor_msgs::msg::Image::ConstSharedPtr& img_msg)
    {
        // Convert ROS img to cv::Mat
        auto img = cv_bridge::toCvShare(img_msg, "rgb8")->image;

        // 录制视频
        if (is_record_)
        {
            // img转换为BGR
            cv::Mat save_img;
            cv::cvtColor(img, save_img, cv::COLOR_RGB2BGR);
            video_writer_.write(save_img);
        }

        // Update params
        detector_->binary_thres = get_parameter("binary_thres").as_int();
        detector_->detect_color = get_parameter("detect_color").as_int();
        detector_->classifier->threshold = get_parameter("classifier_threshold").as_double();

        // 三种检测模式：新装甲（点阵屏） / 前哨站 / 旧四板。
        // new_armor_mode 打开时完全不调用旧 Detector，避免访问旧调试数据（binary_img 等为空）。
        std::vector<Armor> armors;
        cv::Mat new_bgr;  // 新装甲模式使用的 BGR 图像（调试图也画在它上面）
        if (new_armor_mode_ && new_armor_detector_) {
            cv::cvtColor(img, new_bgr, cv::COLOR_RGB2BGR);
            armors = new_armor_detector_->detect(new_bgr);
        } else if (outpost_mode_ && outpost_detector_) {
            armors = outpost_detector_->detect(img);
        } else {
            armors = detector_->detect(img);
        }
        auto final_time = this->now();
        auto latency = (final_time - img_msg->header.stamp).seconds() * 1000;
        RCLCPP_DEBUG_STREAM(this->get_logger(), "Latency: " << latency << "ms");

        // 新装甲模式的可视化：/detector/result_img（绿色四边形 + 黄/白角点 + “红 1 号”标签）
        // 即使 debug=false 也发布，方便 tracker_debug_overlay 直接显示；不访问旧 detector 字段。
        // 性能：没有订阅者时不画图也不编码发布（仿真里 overlay 关掉后省下整帧拷贝/绘制/传输）。
        if (new_armor_mode_ && new_armor_detector_) {
            ensureResultImagePublisher();
            if (result_img_pub_ && result_img_pub_.getNumSubscribers() > 0) {
                cv::Mat bgr = new_bgr.empty() ? cv::Mat() : new_bgr.clone();
                if (bgr.empty()) {
                    cv::cvtColor(img, bgr, cv::COLOR_RGB2BGR);
                }
                new_armor_detector_->drawResults(bgr);
                cv::circle(bgr, cam_center_, 5, cv::Scalar(255, 0, 0), 2);
                std::stringstream latency_ss;
                latency_ss << "Latency: " << std::fixed << std::setprecision(2) << latency << "ms";
                cv::putText(
                    bgr, latency_ss.str(), cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0,
                    cv::Scalar(0, 255, 0), 2);
                cv::Mat rgb;
                cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
                result_img_pub_.publish(
                    cv_bridge::CvImage(img_msg->header, "rgb8", rgb).toImageMsg());
            }
        } else if (debug_)
        {
            binary_img_pub_.publish(
                cv_bridge::CvImage(img_msg->header, "mono8", detector_->binary_img).toImageMsg());

            // Sort lights and armors data by x coordinate
            std::sort(
                detector_->debug_lights.data.begin(), detector_->debug_lights.data.end(),
                [](const auto& l1, const auto& l2) { return l1.center_x < l2.center_x; });
            std::sort(
                detector_->debug_armors.data.begin(), detector_->debug_armors.data.end(),
                [](const auto& a1, const auto& a2) { return a1.center_x < a2.center_x; });

            lights_data_pub_->publish(detector_->debug_lights);
            armors_data_pub_->publish(detector_->debug_armors);

            if (!armors.empty())
            {
                auto all_num_img = detector_->getAllNumbersImage();
                number_img_pub_.publish(
                    *cv_bridge::CvImage(img_msg->header, "mono8", all_num_img).toImageMsg());
            }

            // 按当前模式绘制：前哨站模式画 OutpostDetector 的结果，
            // 否则画普通 Detector 的结果（两者绘制风格一致）
            if (outpost_mode_ && outpost_detector_) {
                outpost_detector_->drawResults(img);
            } else {
                detector_->drawResults(img);
            }
            // Draw camera center
            cv::circle(img, cam_center_, 5, cv::Scalar(255, 0, 0), 2);
            // Draw latency
            std::stringstream latency_ss;
            latency_ss << "Latency: " << std::fixed << std::setprecision(2) << latency << "ms";
            auto latency_s = latency_ss.str();
            cv::putText(
                img, latency_s, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);
            result_img_pub_.publish(cv_bridge::CvImage(img_msg->header, "rgb8", img).toImageMsg());
        }

        return armors;
    }

    void ArmorDetectorNode::createDebugPublishers()
    {
        lights_data_pub_ =
            this->create_publisher<auto_aim_interfaces::msg::DebugLights>("/detector/debug_lights", 10);
        armors_data_pub_ =
            this->create_publisher<auto_aim_interfaces::msg::DebugArmors>("/detector/debug_armors", 10);

        binary_img_pub_ = image_transport::create_publisher(this, "/detector/binary_img");
        number_img_pub_ = image_transport::create_publisher(this, "/detector/number_img");
        result_img_pub_ = image_transport::create_publisher(this, "/detector/result_img");
    }

    void ArmorDetectorNode::destroyDebugPublishers()
    {
        lights_data_pub_.reset();
        armors_data_pub_.reset();

        binary_img_pub_.shutdown();
        number_img_pub_.shutdown();
        result_img_pub_.shutdown();
        result_img_pub_ = image_transport::Publisher();
        // 新装甲模式下 result_img 始终保留
        if (new_armor_mode_) {
            ensureResultImagePublisher();
        }
    }

    void ArmorDetectorNode::publishMarkers()
    {
        using Marker = visualization_msgs::msg::Marker;
        armor_marker_.action = armors_msg_.armors.empty() ? Marker::DELETE : Marker::ADD;
        marker_array_.markers.emplace_back(armor_marker_);
        marker_pub_->publish(marker_array_);
    }
} // namespace rm_auto_aim

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rm_auto_aim::ArmorDetectorNode)
