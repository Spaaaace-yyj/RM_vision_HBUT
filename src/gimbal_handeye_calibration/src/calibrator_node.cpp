#include "gimbal_handeye_calibration/calibrator_node.hpp"

#include <cv_bridge/cv_bridge.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace gimbal_handeye_calibration
{
    namespace
    {
        constexpr double kPi = 3.141592653589793238462643383279502884;
        constexpr double kDegToRad = kPi / 180.0;
        constexpr double kRadToDeg = 180.0 / kPi;

        constexpr int kCanvasWidth = 1560;
        constexpr int kCanvasHeight = 1000;
        constexpr int kImagePanelWidth = 1000;
        constexpr int kImagePanelHeight = 800;
        constexpr int kPanelX = 1000;
        constexpr int kPanelWidth = 560;
        constexpr int kPlotTop = 800;
        constexpr int kPlotHeight = 200;

        std::string formatString(const char* format, ...)
        {
            char buffer[512];
            va_list args;
            va_start(args, format);
            const int count = std::vsnprintf(buffer, sizeof(buffer), format, args);
            va_end(args);
            if (count < 0)
            {
                return std::string();
            }
            return std::string(buffer);
        }

        std::string fitText(const std::string& text, int max_width, double font_scale, int thickness)
        {
            if (max_width <= 0)
            {
                return std::string();
            }
            auto widthOf = [&](const std::string& value)
            {
                int baseline = 0;
                return cv::getTextSize(
                    value, cv::FONT_HERSHEY_SIMPLEX, font_scale, thickness, &baseline).width;
            };
            if (widthOf(text) <= max_width)
            {
                return text;
            }
            std::string shortened = text;
            while (!shortened.empty() && widthOf(shortened + "...") > max_width)
            {
                shortened.pop_back();
            }
            return shortened + "...";
        }

        void putText(cv::Mat& image, int x, int y, const std::string& text,
                     const cv::Scalar& color, double font_scale = 0.46, int thickness = 1,
                     int max_width = -1)
        {
            const std::string fitted = max_width > 0 ? fitText(text, max_width, font_scale, thickness) : text;
            cv::putText(
                image, fitted, cv::Point(x, y), cv::FONT_HERSHEY_SIMPLEX, font_scale, color,
                thickness, cv::LINE_AA);
        }

        void drawSeparator(cv::Mat& image, int x0, int x1, int y)
        {
            cv::line(image, cv::Point(x0, y), cv::Point(x1, y), cv::Scalar(75, 80, 92), 1, cv::LINE_AA);
        }

        bool sameIntrinsics(const CameraIntrinsics& a, const CameraIntrinsics& b)
        {
            if (a.width != b.width || a.height != b.height || !a.valid() || !b.valid())
            {
                return false;
            }
            if (cv::norm(a.camera_matrix, b.camera_matrix, cv::NORM_INF) > 1e-9)
            {
                return false;
            }
            if (a.distortion_coefficients.total() != b.distortion_coefficients.total())
            {
                return false;
            }
            if (a.distortion_coefficients.empty())
            {
                return true;
            }
            return cv::norm(
                a.distortion_coefficients, b.distortion_coefficients, cv::NORM_INF) <= 1e-9;
        }

        bool makeIntrinsics(const sensor_msgs::msg::CameraInfo& message, CameraIntrinsics* out)
        {
            if (message.width == 0 || message.height == 0 || message.k.size() != 9)
            {
                return false;
            }
            CameraIntrinsics intrinsics;
            intrinsics.width = static_cast<int>(message.width);
            intrinsics.height = static_cast<int>(message.height);
            intrinsics.camera_matrix = cv::Mat(3, 3, CV_64F);
            for (int i = 0; i < 9; ++i)
            {
                intrinsics.camera_matrix.at<double>(i / 3, i % 3) = message.k[static_cast<size_t>(i)];
            }
            if (message.d.empty())
            {
                intrinsics.distortion_coefficients = cv::Mat::zeros(1, 5, CV_64F);
            }
            else
            {
                intrinsics.distortion_coefficients =
                    cv::Mat(1, static_cast<int>(message.d.size()), CV_64F);
                for (size_t i = 0; i < message.d.size(); ++i)
                {
                    intrinsics.distortion_coefficients.at<double>(0, static_cast<int>(i)) = message.d[i];
                }
            }
            if (!intrinsics.valid())
            {
                return false;
            }
            *out = std::move(intrinsics);
            return true;
        }

        bool dictionaryFromName(const std::string& name, cv::aruco::PREDEFINED_DICTIONARY_NAME* out)
        {
            static const std::map<std::string, cv::aruco::PREDEFINED_DICTIONARY_NAME> dictionaries = {
                {"DICT_4X4_50", cv::aruco::DICT_4X4_50},
                {"DICT_4X4_100", cv::aruco::DICT_4X4_100},
                {"DICT_4X4_250", cv::aruco::DICT_4X4_250},
                {"DICT_4X4_1000", cv::aruco::DICT_4X4_1000},
                {"DICT_5X5_50", cv::aruco::DICT_5X5_50},
                {"DICT_5X5_100", cv::aruco::DICT_5X5_100},
                {"DICT_5X5_250", cv::aruco::DICT_5X5_250},
                {"DICT_5X5_1000", cv::aruco::DICT_5X5_1000},
                {"DICT_6X6_50", cv::aruco::DICT_6X6_50},
                {"DICT_6X6_100", cv::aruco::DICT_6X6_100},
                {"DICT_6X6_250", cv::aruco::DICT_6X6_250},
                {"DICT_6X6_1000", cv::aruco::DICT_6X6_1000},
                {"DICT_7X7_50", cv::aruco::DICT_7X7_50},
                {"DICT_7X7_100", cv::aruco::DICT_7X7_100},
                {"DICT_7X7_250", cv::aruco::DICT_7X7_250},
                {"DICT_7X7_1000", cv::aruco::DICT_7X7_1000},
                {"DICT_ARUCO_ORIGINAL", cv::aruco::DICT_ARUCO_ORIGINAL},
                {"DICT_APRILTAG_16h5", cv::aruco::DICT_APRILTAG_16h5},
                {"DICT_APRILTAG_25h9", cv::aruco::DICT_APRILTAG_25h9},
                {"DICT_APRILTAG_36h10", cv::aruco::DICT_APRILTAG_36h10},
                {"DICT_APRILTAG_36h11", cv::aruco::DICT_APRILTAG_36h11}
            };
            const auto it = dictionaries.find(name);
            if (it == dictionaries.end())
            {
                return false;
            }
            *out = it->second;
            return true;
        }

        bool poseToRvecTvec(const Pose& pose, cv::Mat* rvec, cv::Mat* tvec)
        {
            cv::Mat rotation(3, 3, CV_64F);
            for (int r = 0; r < 3; ++r)
            {
                for (int c = 0; c < 3; ++c)
                {
                    rotation.at<double>(r, c) = pose.linear()(r, c);
                }
            }
            cv::Rodrigues(rotation, *rvec);
            *tvec = cv::Mat(3, 1, CV_64F);
            tvec->at<double>(0) = pose.translation().x();
            tvec->at<double>(1) = pose.translation().y();
            tvec->at<double>(2) = pose.translation().z();
            return true;
        }

        std::string vecString(const Eigen::Vector3d& v, int precision = 4)
        {
            std::ostringstream stream;
            stream << std::fixed << std::setprecision(precision) << '[' << v.x() << ", " << v.y() <<
                ", " << v.z() << ']';
            return stream.str();
        }

        std::string formatScalar(double value, int precision = 3)
        {
            std::ostringstream stream;
            stream << std::fixed << std::setprecision(precision) << value;
            return stream.str();
        }

        cv::Scalar viewErrorColor(double rms_px)
        {
            if (rms_px <= 1.0)
            {
                return cv::Scalar(80, 210, 110);
            }
            if (rms_px <= 2.0)
            {
                return cv::Scalar(60, 180, 240);
            }
            return cv::Scalar(70, 70, 240);
        }
    } // namespace

    CalibratorNode::CalibratorNode(const rclcpp::NodeOptions& options)
        : Node("gimbal_handeye_calibrator", options)
    {
        declareParameters();
        setupDetector();

        std::error_code ec;
        std::filesystem::create_directories(output_dir_, ec);
        if (ec)
        {
            throw std::runtime_error(
                "Cannot create output_dir '" + output_dir_ + "': " + ec.message());
        }
        session_path_ = session_path_.empty()
                            ? (std::filesystem::path(output_dir_) / "session.yaml").string()
                            : session_path_;
        result_path_ = (std::filesystem::path(output_dir_) / "result.yaml").string();
        urdf_snippet_path_ =
            (std::filesystem::path(output_dir_) / "urdf_camera_joint.txt").string();

        solver_ = HandEyeSolver(solver_options_);
        auto_capture_ = auto_capture_on_start_;

        if (load_existing_session_ && std::filesystem::exists(session_path_))
        {
            loadSessionFromDisk();
        }
        else
        {
            updateCoverage();
        }

        createSubscriptions();
        setupUi();

        RCLCPP_INFO(
            this->get_logger(),
            "Gimbal camera hand-eye calibrator ready. image=%s camera_info=%s gimbal=%s",
            image_topic_.c_str(), camera_info_topic_.c_str(), gimbal_feed_topic_.c_str());
        RCLCPP_INFO(
            this->get_logger(),
            "Joint mapping: yaw_joint = %.1f * feed + %.3f deg, pitch_joint = %.1f * feed + %.3f deg",
            context_.yaw_sign, context_.yaw_offset_deg, context_.pitch_sign,
            context_.pitch_offset_deg);
    RCLCPP_INFO(this->get_logger(), "Target: %s", targetDescription().c_str());
        RCLCPP_INFO(
            this->get_logger(),
            "Session: %s  |  result: %s  |  %zu samples loaded",
            std::filesystem::absolute(session_path_).string().c_str(),
            std::filesystem::absolute(result_path_).string().c_str(), samples_.size());
        RCLCPP_INFO(
            this->get_logger(),
            "Keep the AprilTag fixed. Move the gimbal in BOTH yaw and pitch, press [Space] "
            "to capture, [C] to calibrate. Keys: A auto, U undo, R clear, S save, Q quit.");
    }

    CalibratorNode::~CalibratorNode()
    {
        if (auto_save_session_ && !samples_.empty())
        {
            saveSessionToDisk(false);
        }
        if (show_ui_)
        {
            try
            {
                cv::destroyWindow(window_name_);
            }
            catch (const cv::Exception&)
            {
            }
        }
    }

    void CalibratorNode::declareParameters()
    {
        image_topic_ = declare_parameter<std::string>("image_topic", "/image_raw");
        camera_info_topic_ = declare_parameter<std::string>("camera_info_topic", "/camera_info");
        gimbal_feed_topic_ = declare_parameter<std::string>("gimbal_feed_topic", "/gimbal_feed");
        output_dir_ = declare_parameter<std::string>("output_dir", "./handeye_output");
        session_path_ = declare_parameter<std::string>("session_file", "");
        load_existing_session_ = declare_parameter<bool>("load_existing_session", true);
        auto_save_session_ = declare_parameter<bool>("auto_save_session", true);
        auto_capture_on_start_ = declare_parameter<bool>("auto_capture_on_start", false);
        show_ui_ = declare_parameter<bool>("show_ui", true);
        window_name_ = declare_parameter<std::string>(
            "window_name", "Gimbal Camera Hand-Eye Calibration");

        context_.dictionary = declare_parameter<std::string>("dictionary", "DICT_APRILTAG_36h11");
        context_.target_type =
            declare_parameter<std::string>("target_type", "aprilgrid");
        const int tag_cols = declare_parameter<int>("tagCols", 8);
        const int tag_rows = declare_parameter<int>("tagRows", 5);
        const double tag_size = declare_parameter<double>("tagSize", 0.025);
        const double tag_spacing = declare_parameter<double>("tagSpacing", 0.3);
        context_.marker_id = declare_parameter<int>("marker_id", 0);
        context_.marker_size_m = declare_parameter<double>("marker_size", 0.035);
        context_.board_rows = declare_parameter<int>("board_rows", 3);
        context_.board_columns = declare_parameter<int>("board_columns", 3);
        context_.board_separation_m =
            declare_parameter<double>("board_separation", 0.02);
        context_.board_first_marker_id =
            declare_parameter<int>("board_first_marker_id", 0);
        // ROS 2 cannot distinguish an empty YAML sequence from "unset" for a
        // vector parameter, so -1 is used as the "use board_first_marker_id"
        // sentinel.  The key can simply be omitted in the parameter file.
        const std::vector<int64_t> board_marker_ids =
            declare_parameter<std::vector<int64_t>>(
                "board_marker_ids", std::vector<int64_t>{-1});
        if (!(board_marker_ids.size() == 1 && board_marker_ids.front() == -1))
        {
            context_.board_marker_ids.assign(
                board_marker_ids.begin(), board_marker_ids.end());
        }
        context_.yaw_sign = declare_parameter<double>("yaw_sign", -1.0);
        context_.pitch_sign = declare_parameter<double>("pitch_sign", -1.0);
        context_.yaw_offset_deg = declare_parameter<double>("yaw_offset_deg", 0.0);
        context_.pitch_offset_deg = declare_parameter<double>("pitch_offset_deg", 0.0);
        context_.camera_link_to_optical_rpy_deg =
            declare_parameter<std::vector<double>>(
                "camera_link_to_optical_rpy_deg", std::vector<double>{-90.0, 0.0, -90.0});
        context_.base_frame = declare_parameter<std::string>("base_frame", "odom");
        context_.pitch_frame = declare_parameter<std::string>("pitch_frame", "pitch_link");
        context_.camera_link_frame = declare_parameter<std::string>("camera_link_frame", "camera_link");
        context_.camera_optical_frame =
            declare_parameter<std::string>("camera_optical_frame", "camera_optical_frame");

        corner_refinement_ = declare_parameter<bool>("corner_refinement", true);
        min_marker_area_px_ = declare_parameter<double>("min_marker_area_px", 400.0);
        max_reprojection_error_px_ =
            declare_parameter<double>("max_reprojection_error_px", 2.0);
        max_gimbal_age_sec_ = declare_parameter<double>("max_gimbal_age_sec", 0.2);
        stable_window_sec_ = declare_parameter<double>("stable_window_sec", 0.5);
        stable_angle_tol_deg_ = declare_parameter<double>("stable_angle_tol_deg", 0.4);
        min_auto_capture_interval_sec_ =
            declare_parameter<double>("min_auto_capture_interval_sec", 0.5);
        min_sample_separation_deg_ =
            declare_parameter<double>("min_sample_separation_deg", 3.0);
        max_samples_ = declare_parameter<int>("max_samples", 60);
        min_visible_board_markers_ =
            declare_parameter<int>("min_visible_board_markers", 2);

        solver_options_.min_samples = declare_parameter<int>("min_samples", 12);
        solver_options_.min_yaw_span_deg =
            declare_parameter<double>("min_yaw_span_deg", 20.0);
        solver_options_.min_pitch_span_deg =
            declare_parameter<double>("min_pitch_span_deg", 15.0);
        solver_options_.min_grid_cells = declare_parameter<int>("min_grid_cells", 4);
        solver_options_.grid_yaw_deg = declare_parameter<double>("grid_yaw_deg", 15.0);
        solver_options_.grid_pitch_deg = declare_parameter<double>("grid_pitch_deg", 10.0);
        solver_options_.huber_delta_px = declare_parameter<double>("huber_delta_px", 2.0);
        solver_options_.inlier_threshold_px =
            declare_parameter<double>("inlier_threshold_px", 3.0);
        solver_options_.max_rms_px =
            declare_parameter<double>("max_calibration_rms_px", 2.0);
        solver_options_.max_iterations = declare_parameter<int>("max_iterations", 60);

        auto require = [](bool condition, const std::string& message)
        {
            if (!condition)
            {
                throw std::runtime_error(message);
            }
        };
        if (isAprilGridTarget(context_))
        {
            require(
                tag_cols > 0 && tag_rows > 0,
                "tagCols and tagRows must be positive for an AprilGrid");
            require(tag_size > 0.0, "tagSize must be positive for an AprilGrid");
            require(
                tag_spacing >= 0.0,
                "tagSpacing (gap / tagSize ratio) must be non-negative");
            // AprilGrid geometry is normalized into the generic grid fields so
            // downstream PnP/session logic can stay target-agnostic.
            context_.board_columns = tag_cols;
            context_.board_rows = tag_rows;
            context_.marker_size_m = tag_size;
            context_.board_separation_m = tag_size * tag_spacing;
            // Keep optional explicit IDs / first ID as declared.  With the
            // default board_first_marker_id=0 and no board_marker_ids this is
            // the standard Kalibr sequential layout.
        }
        require(!image_topic_.empty(), "image_topic must not be empty");
        require(!camera_info_topic_.empty(), "camera_info_topic must not be empty");
        require(!gimbal_feed_topic_.empty(), "gimbal_feed_topic must not be empty");
        require(!output_dir_.empty(), "output_dir must not be empty");
        std::string target_error;
        require(
            validateTargetContext(context_, &target_error),
            "Invalid target configuration: " + target_error);
        require(std::abs(context_.yaw_sign) > 1e-9, "yaw_sign must be non-zero");
        require(std::abs(context_.pitch_sign) > 1e-9, "pitch_sign must be non-zero");
        require(
            context_.camera_link_to_optical_rpy_deg.size() == 3,
            "camera_link_to_optical_rpy_deg must contain exactly 3 values");
        require(min_marker_area_px_ > 0.0, "min_marker_area_px must be positive");
        require(
            max_reprojection_error_px_ > 0.0, "max_reprojection_error_px must be positive");
        require(max_gimbal_age_sec_ > 0.0, "max_gimbal_age_sec must be positive");
        require(stable_window_sec_ >= 0.0, "stable_window_sec must be non-negative");
        require(stable_angle_tol_deg_ > 0.0, "stable_angle_tol_deg must be positive");
        require(
            min_auto_capture_interval_sec_ >= 0.0,
            "min_auto_capture_interval_sec must be non-negative");
        require(
            min_sample_separation_deg_ >= 0.0,
            "min_sample_separation_deg must be non-negative");
        require(max_samples_ >= solver_options_.min_samples, "max_samples must be >= min_samples");
        if (isGridTarget(context_))
        {
            const int board_markers = context_.board_rows * context_.board_columns;
            require(
                min_visible_board_markers_ >= 1 &&
                min_visible_board_markers_ <= board_markers,
                "min_visible_board_markers must be between 1 and board_rows * board_columns");
        }
        require(solver_options_.min_samples >= 4, "min_samples must be >= 4");
        require(solver_options_.min_yaw_span_deg > 0.0, "min_yaw_span_deg must be positive");
        require(solver_options_.min_pitch_span_deg > 0.0, "min_pitch_span_deg must be positive");
        require(solver_options_.min_grid_cells >= 1, "min_grid_cells must be >= 1");
        require(solver_options_.grid_yaw_deg > 0.0, "grid_yaw_deg must be positive");
        require(solver_options_.grid_pitch_deg > 0.0, "grid_pitch_deg must be positive");
        require(solver_options_.huber_delta_px >= 0.0, "huber_delta_px must be non-negative");
        require(
            solver_options_.inlier_threshold_px > 0.0,
            "inlier_threshold_px must be positive");
        require(solver_options_.max_rms_px > 0.0, "max_calibration_rms_px must be positive");
        require(solver_options_.max_iterations > 0, "max_iterations must be positive");
    }

    void CalibratorNode::setupDetector()
    {
        cv::aruco::PREDEFINED_DICTIONARY_NAME dictionary_name;
        if (!dictionaryFromName(context_.dictionary, &dictionary_name))
        {
            throw std::runtime_error(
                "Unsupported dictionary '" + context_.dictionary +
                "'. Use a name such as DICT_APRILTAG_36h11.");
        }
        dictionary_ = cv::aruco::getPredefinedDictionary(dictionary_name);

        target_marker_ids_ = targetMarkerIds(context_);
        target_marker_object_points_.clear();
        for (const int id : target_marker_ids_)
        {
            std::vector<cv::Point3f> object_points;
            if (!targetMarkerObjectPoints(context_, id, &object_points))
            {
                throw std::runtime_error(
                    "Cannot build target object points for marker id " + std::to_string(id));
            }
            target_marker_object_points_[id] = std::move(object_points);
        }
        expected_markers_ = static_cast<int>(target_marker_ids_.size());
        if (isGridTarget(context_))
        {
            min_visible_markers_ = min_visible_board_markers_;
            board_width_m_ =
                context_.board_columns * context_.marker_size_m +
                (context_.board_columns - 1) * context_.board_separation_m;
            board_height_m_ =
                context_.board_rows * context_.marker_size_m +
                (context_.board_rows - 1) * context_.board_separation_m;
            target_axis_length_m_ = std::max(
                0.05, std::max(board_width_m_, board_height_m_) * 0.35);
        }
        else
        {
            min_visible_markers_ = 1;
            board_width_m_ = context_.marker_size_m;
            board_height_m_ = context_.marker_size_m;
            target_axis_length_m_ = context_.marker_size_m * 0.8;
        }

        detector_parameters_ = cv::aruco::DetectorParameters::create();
        detector_parameters_->cornerRefinementMethod =
            corner_refinement_ ? cv::aruco::CORNER_REFINE_SUBPIX : cv::aruco::CORNER_REFINE_NONE;
        detector_parameters_->cornerRefinementWinSize = 5;
        detector_parameters_->cornerRefinementMaxIterations = 30;
        detector_parameters_->cornerRefinementMinAccuracy = 0.1;
    }

    void CalibratorNode::createSubscriptions()
    {
        image_subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
            image_topic_, rclcpp::SensorDataQoS(),
            std::bind(&CalibratorNode::imageCallback, this, std::placeholders::_1));
        camera_info_subscription_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
            camera_info_topic_, rclcpp::SensorDataQoS(),
            std::bind(&CalibratorNode::cameraInfoCallback, this, std::placeholders::_1));
        gimbal_subscription_ =
            this->create_subscription<auto_aim_interfaces::msg::GimbalFeed>(
                gimbal_feed_topic_, rclcpp::SensorDataQoS(),
                std::bind(&CalibratorNode::gimbalFeedCallback, this, std::placeholders::_1));
    }

    void CalibratorNode::setupUi()
    {
        if (!show_ui_)
        {
            return;
        }
        try
        {
            cv::namedWindow(window_name_, cv::WINDOW_NORMAL);
            cv::resizeWindow(window_name_, 1400, 900);
        }
        catch (const cv::Exception& e)
        {
            show_ui_ = false;
            RCLCPP_ERROR(
                this->get_logger(),
                "Cannot open OpenCV window (%s). Set show_ui:=false for headless use.", e.what());
        }
    }

    void CalibratorNode::cameraInfoCallback(
        const sensor_msgs::msg::CameraInfo::SharedPtr message)
    {
        CameraIntrinsics live;
        if (!makeIntrinsics(*message, &live))
        {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 2000,
                "Ignoring invalid camera_info (width=%u height=%u, k.size=%zu)",
                message->width, message->height, message->k.size());
            return;
        }

        const bool had_intrinsics = intrinsics_valid_;
        const bool changed = had_intrinsics && !sameIntrinsics(intrinsics_, live);
        if (session_loaded_ && had_intrinsics &&
            (live.width != intrinsics_.width || live.height != intrinsics_.height))
        {
            // Stored corners are expressed in the session image resolution.  Mixing
            // them with a different live camera_info would silently corrupt the result.
            RCLCPP_ERROR(
                this->get_logger(),
                "Camera_info resolution %dx%d differs from loaded session %dx%d. "
                "Delete/rename the session, use a new output_dir, or start with "
                "load_existing_session:=false; refusing to mix incompatible data.",
                live.width, live.height, intrinsics_.width, intrinsics_.height);
            rclcpp::shutdown();
            return;
        }
        if (changed || !had_intrinsics)
        {
            intrinsics_ = live;
            intrinsics_valid_ = true;
            live_camera_info_ready_ = true;
            if (changed)
            {
                if (result_valid_)
                {
                    invalidateResult();
                    calibration_message_ = "Camera intrinsics changed; recalibrate";
                }
                if (session_loaded_)
                {
                    RCLCPP_WARN(
                        this->get_logger(),
                        "Live camera_info differs from the session intrinsics; "
                        "all samples will be solved with the live intrinsics");
                }
                else
                {
                    RCLCPP_WARN(
                        this->get_logger(),
                        "Camera intrinsics changed; subsequent samples will use the new camera_info");
                }
            }
            else
            {
                RCLCPP_INFO(
                    this->get_logger(),
                    "Camera intrinsics ready: %dx%d fx=%.2f fy=%.2f cx=%.2f cy=%.2f",
                    live.width, live.height, live.camera_matrix.at<double>(0, 0),
                    live.camera_matrix.at<double>(1, 1), live.camera_matrix.at<double>(0, 2),
                    live.camera_matrix.at<double>(1, 2));
            }
        }
        else
        {
            // Keep the exact live message contents (including width/height) current.
            if (intrinsics_.width != live.width || intrinsics_.height != live.height)
            {
                intrinsics_ = live;
            }
            live_camera_info_ready_ = true;
        }
    }

    void CalibratorNode::gimbalFeedCallback(
        const auto_aim_interfaces::msg::GimbalFeed::SharedPtr message)
    {
        const double yaw_feed = static_cast<double>(message->yaw);
        const double pitch_feed = static_cast<double>(message->pitch);
        if (!std::isfinite(yaw_feed) || !std::isfinite(pitch_feed))
        {
            return;
        }
        const int64_t stamp_ns = this->now().nanoseconds();
        const double yaw_joint = wrapToPi(
            context_.yaw_sign * yaw_feed + context_.yaw_offset_deg * kDegToRad);
        const double pitch_joint = wrapToPi(
            context_.pitch_sign * pitch_feed + context_.pitch_offset_deg * kDegToRad);

        std::lock_guard<std::mutex> lock(gimbal_mutex_);
        latest_gimbal_stamp_ns_ = stamp_ns;
        latest_yaw_feed_ = yaw_feed;
        latest_pitch_feed_ = pitch_feed;
        latest_yaw_joint_ = yaw_joint;
        latest_pitch_joint_ = pitch_joint;
        gimbal_history_.push_back({stamp_ns, yaw_joint, pitch_joint});

        const int64_t keep_ns = static_cast<int64_t>(
            std::max(stable_window_sec_ * 3.0, 2.0) * 1e9);
        while (!gimbal_history_.empty() &&
            gimbal_history_.front().stamp_ns < stamp_ns - keep_ns)
        {
            gimbal_history_.pop_front();
        }
    }

    CalibratorNode::GimbalSnapshot CalibratorNode::gimbalSnapshot(int64_t now_ns) const
    {
        GimbalSnapshot snapshot;
        std::lock_guard<std::mutex> lock(gimbal_mutex_);
        if (latest_gimbal_stamp_ns_ == 0)
        {
            return snapshot;
        }
        snapshot.seen = true;
        snapshot.yaw_feed = latest_yaw_feed_;
        snapshot.pitch_feed = latest_pitch_feed_;
        snapshot.yaw_joint = latest_yaw_joint_;
        snapshot.pitch_joint = latest_pitch_joint_;
        const int64_t age_ns = std::max<int64_t>(0, now_ns - latest_gimbal_stamp_ns_);
        snapshot.age_ms = static_cast<double>(age_ns) * 1e-6;
        snapshot.fresh = snapshot.age_ms <= max_gimbal_age_sec_ * 1000.0;
        if (!snapshot.fresh)
        {
            return snapshot;
        }

        if (stable_window_sec_ <= 0.0)
        {
            snapshot.stable = true;
            return snapshot;
        }

        const int64_t window_ns = static_cast<int64_t>(stable_window_sec_ * 1e9);
        bool has_entry = false;
        int64_t oldest_stamp_ns = 0;
        double min_yaw = 0.0;
        double max_yaw = 0.0;
        double min_pitch = 0.0;
        double max_pitch = 0.0;
        for (const auto& entry : gimbal_history_)
        {
            if (entry.stamp_ns < now_ns - window_ns)
            {
                continue;
            }
            const double relative_yaw = wrapToPi(entry.yaw - latest_yaw_joint_);
            const double relative_pitch = entry.pitch - latest_pitch_joint_;
            if (!has_entry)
            {
                has_entry = true;
                oldest_stamp_ns = entry.stamp_ns;
                min_yaw = max_yaw = relative_yaw;
                min_pitch = max_pitch = relative_pitch;
            }
            else
            {
                min_yaw = std::min(min_yaw, relative_yaw);
                max_yaw = std::max(max_yaw, relative_yaw);
                min_pitch = std::min(min_pitch, relative_pitch);
                max_pitch = std::max(max_pitch, relative_pitch);
                oldest_stamp_ns = std::min(oldest_stamp_ns, entry.stamp_ns);
            }
        }
        if (!has_entry || oldest_stamp_ns > now_ns - window_ns * 4 / 5)
        {
            return snapshot;
        }
        const double tolerance = stable_angle_tol_deg_ * kDegToRad;
        snapshot.stable =
            (max_yaw - min_yaw) <= tolerance && (max_pitch - min_pitch) <= tolerance;
        return snapshot;
    }

    CalibratorNode::Detection CalibratorNode::detectTarget(const cv::Mat& gray)
    {
        Detection detection;
        detection.expected_markers = expected_markers_;
        std::vector<std::vector<cv::Point2f>> corners;
        std::vector<int> ids;
        try
        {
            if (isAprilGridTarget(context_))
            {
                // Kalibr AprilGrid uses a 2-cell black tag border and its black
                // corner blocks can touch the tag borders.  OpenCV 4.5's
                // detectMarkers cannot decode that layout, so use libapriltag.
                // A 1-cell family is kept as a fallback for other AprilGrids.
                std::vector<AprilTagDetection> native_detections;
                if (!apriltag_detector_.detect(gray, 2, &native_detections) ||
                    native_detections.empty())
                {
                    apriltag_detector_.detect(gray, 1, &native_detections);
                }
                for (const auto& tag : native_detections)
                {
                    corners.push_back(tag.corners);
                    ids.push_back(tag.id);
                }
            }
            else
            {
                cv::aruco::detectMarkers(
                    gray, dictionary_, corners, ids, detector_parameters_);
            }
        }
        catch (const cv::Exception&)
        {
            detection.note = "ArUco/AprilTag detection failed";
            return detection;
        }
        detection.detected_corners = corners;
        detection.detected_ids = ids;

        double minimum_area = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < ids.size(); ++i)
        {
            const int id = ids[i];
            if (!isTargetMarker(id) || corners[i].size() != 4)
            {
                continue;
            }
            const auto object_it = target_marker_object_points_.find(id);
            if (object_it == target_marker_object_points_.end())
            {
                continue;
            }
            const double area = std::abs(cv::contourArea(corners[i]));
            minimum_area = std::min(minimum_area, area);
            detection.total_area_px += area;
            detection.visible_markers += 1;
            detection.visible_target_ids.push_back(id);
            detection.target_corners.insert(
                detection.target_corners.end(), corners[i].begin(), corners[i].end());
            detection.target_object_points.insert(
                detection.target_object_points.end(),
                object_it->second.begin(), object_it->second.end());
        }

        if (detection.visible_markers == 0)
        {
            if (ids.empty())
            {
                detection.note = "AprilTag target not detected";
            }
            else if (isGridTarget(context_))
            {
                std::ostringstream stream;
                stream << "Target IDs not visible (detected:";
                for (const int id : ids)
                {
                    stream << ' ' << id;
                }
                stream << ")";
                detection.note = stream.str();
            }
            else
            {
                std::ostringstream stream;
                stream << "Expected tag " << context_.marker_id << ", detected:";
                for (const int id : ids)
                {
                    stream << ' ' << id;
                }
                detection.note = stream.str();
            }
            return detection;
        }

        detection.target_found = true;
        detection.area_px = std::isfinite(minimum_area) ? minimum_area : 0.0;
        detection.visible_enough =
            detection.visible_markers >= min_visible_markers_;
        if (!detection.visible_enough)
        {
            detection.note = formatString(
                "Board: %d/%d markers visible, need at least %d",
                detection.visible_markers, expected_markers_, min_visible_markers_);
            return detection;
        }
        if (!intrinsics_valid_)
        {
            detection.note = "Waiting for camera_info (intrinsics required)";
            return detection;
        }
        if (detection.target_corners.size() < 4 ||
            detection.target_corners.size() != detection.target_object_points.size())
        {
            detection.note = "Target corner/object point mismatch";
            return detection;
        }

        const bool square_marker =
            !isGridTarget(context_) && detection.target_corners.size() == 4;
        if (!solvePlanarTargetPose(
            detection.target_corners, detection.target_object_points, intrinsics_,
            square_marker, &detection.T_cam_target,
            &detection.reprojection_error_px))
        {
            detection.note = "PnP failed";
            return detection;
        }
        detection.pnp_ok = true;
        detection.note = formatString(
            "%d/%d target markers, PnP OK",
            detection.visible_markers, expected_markers_);
        return detection;
    }

    bool CalibratorNode::isTargetMarker(int id) const
    {
        return target_marker_object_points_.find(id) != target_marker_object_points_.end();
    }

    bool CalibratorNode::tooCloseToExistingSample(const GimbalSnapshot& gimbal) const
    {
        if (min_sample_separation_deg_ <= 0.0)
        {
            return false;
        }
        for (const auto& sample : samples_)
        {
            const double dyaw = wrapToPi(sample.yaw - gimbal.yaw_joint);
            const double dpitch = sample.pitch - gimbal.pitch_joint;
            const double distance_deg =
                std::hypot(dyaw, dpitch) * kRadToDeg;
            if (distance_deg < min_sample_separation_deg_)
            {
                return true;
            }
        }
        return false;
    }

    bool CalibratorNode::captureEligible(const Detection& detection,
                                         const GimbalSnapshot& gimbal,
                                         std::string* reason) const
    {
        auto reject = [&](const std::string& text)
        {
            if (reason != nullptr)
            {
                *reason = text;
            }
            return false;
        };
        if (!live_camera_info_ready_ || !intrinsics_valid_)
        {
            return reject("waiting for live camera_info");
        }
        if (!detection.target_found)
        {
            return reject(
                detection.note.empty() ? "AprilTag target not detected" : detection.note);
        }
        if (!detection.visible_enough)
        {
            return reject(
                formatString(
                    "only %d/%d target markers visible (need %d)",
                    detection.visible_markers, detection.expected_markers,
                    min_visible_markers_));
        }
        if (!detection.pnp_ok)
        {
            return reject(detection.note.empty() ? "PnP failed" : detection.note);
        }
        if (!gimbal.seen)
        {
            return reject("waiting for GimbalFeed");
        }
        if (!gimbal.fresh)
        {
            return reject("GimbalFeed is stale");
        }
        if (!gimbal.stable)
        {
            return reject("gimbal is moving");
        }
        if (detection.area_px < min_marker_area_px_)
        {
            return reject(
                formatString(
                    "smallest visible marker area %.0f px^2 < %.0f px^2",
                    detection.area_px, min_marker_area_px_));
        }
        if (detection.reprojection_error_px > max_reprojection_error_px_)
        {
            return reject(
                formatString(
                    "PnP error %.2f px > %.2f px", detection.reprojection_error_px,
                    max_reprojection_error_px_));
        }
        if (static_cast<int>(samples_.size()) >= max_samples_)
        {
            return reject("maximum sample count reached");
        }
        if (tooCloseToExistingSample(gimbal))
        {
            return reject(
                formatString(
                    "too close to an existing sample (< %.1f deg)",
                    min_sample_separation_deg_));
        }
        if (reason != nullptr)
        {
            reason->clear();
        }
        return true;
    }

    void CalibratorNode::addSample(const Detection& detection,
                                   const GimbalSnapshot& gimbal,
                                   const builtin_interfaces::msg::Time& image_stamp,
                                   int64_t now_ns)
    {
        Observation observation;
        observation.stamp =
            static_cast<double>(image_stamp.sec) +
            static_cast<double>(image_stamp.nanosec) * 1e-9;
        observation.yaw = gimbal.yaw_joint;
        observation.pitch = gimbal.pitch_joint;
        observation.yaw_feed = gimbal.yaw_feed;
        observation.pitch_feed = gimbal.pitch_feed;
        observation.image_points = detection.target_corners;
        observation.object_points = detection.target_object_points;
        observation.marker_ids = detection.visible_target_ids;
        observation.pnp_reprojection_error_px = detection.reprojection_error_px;
        samples_.push_back(observation);
        last_capture_time_ns_ = now_ns;
        invalidateResult();
        updateCoverage();
        acquisition_message_ = formatString(
            "Captured sample %zu", samples_.size());
        if (coverage_.ready)
        {
            acquisition_message_ += " - coverage ready, press C";
        }
        else
        {
            acquisition_message_ += " - " + coverage_.issues.front();
        }
        if (auto_save_session_)
        {
            saveSessionToDisk(false);
        }
        RCLCPP_INFO(
            this->get_logger(),
            "Captured sample %zu: %d markers, yaw_joint=%.3f deg pitch_joint=%.3f deg, "
            "yaw_span=%.1f pitch_span=%.1f cells=%d %s",
            samples_.size(), detection.visible_markers,
            observation.yaw * kRadToDeg, observation.pitch * kRadToDeg,
            coverage_.yaw_span_deg, coverage_.pitch_span_deg, coverage_.grid_cells,
            coverage_.ready ? "READY" : "NOT READY");
    }

    void CalibratorNode::autoCapture(const Detection& detection,
                                     const GimbalSnapshot& gimbal,
                                     const builtin_interfaces::msg::Time& image_stamp,
                                     int64_t now_ns)
    {
        if (!auto_capture_)
        {
            return;
        }
        if (static_cast<int>(samples_.size()) >= max_samples_)
        {
            auto_capture_ = false;
            acquisition_message_ = "Auto capture stopped: maximum sample count reached";
            return;
        }
        if (last_capture_time_ns_ != 0 &&
            now_ns - last_capture_time_ns_ <
            static_cast<int64_t>(min_auto_capture_interval_sec_ * 1e9))
        {
            return;
        }
        std::string reason;
        if (!captureEligible(detection, gimbal, &reason))
        {
            return;
        }
        addSample(detection, gimbal, image_stamp, now_ns);
        if (static_cast<int>(samples_.size()) >= max_samples_)
        {
            auto_capture_ = false;
            acquisition_message_ += "; auto capture stopped at max samples";
        }
    }

    void CalibratorNode::calibrate()
    {
        auto_capture_ = false;
        if (!intrinsics_valid_)
        {
            calibration_message_ = "Calibration failed: waiting for camera_info";
            RCLCPP_WARN(this->get_logger(), "%s", calibration_message_.c_str());
            return;
        }
        if (samples_.size() < 4)
        {
            calibration_message_ = "Calibration failed: need at least 4 samples";
            RCLCPP_WARN(this->get_logger(), "%s", calibration_message_.c_str());
            return;
        }
        updateCoverage();
        if (!coverage_.ready)
        {
            std::ostringstream stream;
            stream << "Calibration blocked: ";
            for (size_t i = 0; i < coverage_.issues.size(); ++i)
            {
                if (i != 0)
                {
                    stream << "; ";
                }
                stream << coverage_.issues[i];
            }
            calibration_message_ = stream.str();
            RCLCPP_WARN(this->get_logger(), "%s", calibration_message_.c_str());
            return;
        }

        RCLCPP_INFO(
            this->get_logger(),
            "Running hand-eye calibration with %zu samples (yaw span %.1f deg, "
            "pitch span %.1f deg, %d grid cells)...",
            samples_.size(), coverage_.yaw_span_deg, coverage_.pitch_span_deg,
            coverage_.grid_cells);
        CalibrationResult result = solver_.solve(samples_, intrinsics_, context_);
        if (!result.success)
        {
            result_valid_ = false;
            calibration_message_ = "Calibration failed: " + result.message;
            RCLCPP_ERROR(this->get_logger(), "%s", calibration_message_.c_str());
            return;
        }

        result_ = std::move(result);
        result_valid_ = true;
        calibration_message_ = result_.message;
        if (result_.quality_ok)
        {
            RCLCPP_INFO(
                this->get_logger(),
                "Calibration OK: RMS=%.3f px, max=%.3f px, inliers %d/%d, condition=%.3g",
                result_.rms_px, result_.max_px, result_.inlier_views, result_.sample_count,
                result_.condition_number);
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "%s", calibration_message_.c_str());
        }
        RCLCPP_INFO(
            this->get_logger(),
            "T_pitch_camera_optical: t=[%.5f %.5f %.5f] m, rpy=[%.3f %.3f %.3f] deg",
            result_.T_pitch_camera_optical.translation().x(),
            result_.T_pitch_camera_optical.translation().y(),
            result_.T_pitch_camera_optical.translation().z(),
            poseRpyDeg(result_.T_pitch_camera_optical).x(),
            poseRpyDeg(result_.T_pitch_camera_optical).y(),
            poseRpyDeg(result_.T_pitch_camera_optical).z());
        RCLCPP_INFO(
            this->get_logger(),
            "URDF camera_joint (pitch_link -> camera_link): xyz=[%.6f %.6f %.6f] m, "
            "rpy=[%.6f %.6f %.6f] rad",
            result_.T_pitch_camera_link.translation().x(),
            result_.T_pitch_camera_link.translation().y(),
            result_.T_pitch_camera_link.translation().z(),
            poseRpyDeg(result_.T_pitch_camera_link).x() * kDegToRad,
            poseRpyDeg(result_.T_pitch_camera_link).y() * kDegToRad,
            poseRpyDeg(result_.T_pitch_camera_link).z() * kDegToRad);

        saveCalibrationResult(true);
    }

    void CalibratorNode::invalidateResult()
    {
        result_valid_ = false;
        result_ = CalibrationResult();
    }

    void CalibratorNode::updateCoverage()
    {
        coverage_ = solver_.evaluateCoverage(samples_);
    }

    void CalibratorNode::undoLastSample()
    {
        if (samples_.empty())
        {
            acquisition_message_ = "Nothing to undo";
            return;
        }
        samples_.pop_back();
        last_capture_time_ns_ = 0;
        invalidateResult();
        updateCoverage();
        acquisition_message_ = formatString(
            "Removed last sample (%zu left)", samples_.size());
        if (auto_save_session_)
        {
            saveSessionToDisk(false);
        }
    }

    void CalibratorNode::clearSamples()
    {
        samples_.clear();
        last_capture_time_ns_ = 0;
        session_loaded_ = false;
        invalidateResult();
        updateCoverage();
        acquisition_message_ = "Cleared all samples";
        calibration_message_ = "Not calibrated yet";
        if (auto_save_session_)
        {
            saveSessionToDisk(false);
        }
    }

    bool CalibratorNode::loadSessionFromDisk()
    {
        SessionData session;
        std::string error;
        if (!loadSessionFile(session_path_, &session, &error))
        {
            RCLCPP_ERROR(
                this->get_logger(), "Cannot load session '%s': %s",
                session_path_.c_str(), error.c_str());
            calibration_message_ = "Cannot load session: " + error;
            return false;
        }

        const auto near = [](double a, double b, double tolerance)
        {
            return std::abs(a - b) <= tolerance;
        };
        if (session.context.target_type != context_.target_type)
        {
            const std::string message =
                "Session target_type '" + session.context.target_type +
                "' differs from current '" + context_.target_type +
                "'.  Use the matching target_type, delete the session, or set "
                "load_existing_session:=false.";
            RCLCPP_ERROR(this->get_logger(), "%s", message.c_str());
            calibration_message_ = message;
            return false;
        }
        if (!near(session.context.marker_size_m, context_.marker_size_m, 1e-9))
        {
            const std::string message = formatString(
                "Session marker_size %.6f differs from parameter %.6f. "
                "Restore marker_size, delete the session, or set load_existing_session:=false.",
                session.context.marker_size_m, context_.marker_size_m);
            RCLCPP_ERROR(this->get_logger(), "%s", message.c_str());
            calibration_message_ = message;
            return false;
        }
        if (!near(session.context.yaw_sign, context_.yaw_sign, 1e-9) ||
            !near(session.context.pitch_sign, context_.pitch_sign, 1e-9) ||
            !near(session.context.yaw_offset_deg, context_.yaw_offset_deg, 1e-9) ||
            !near(session.context.pitch_offset_deg, context_.pitch_offset_deg, 1e-9))
        {
            const std::string message =
                "Session was captured with different yaw/pitch sign or offset settings. "
                "Restore those parameters, delete the session, or set load_existing_session:=false.";
            RCLCPP_ERROR(this->get_logger(), "%s", message.c_str());
            calibration_message_ = message;
            return false;
        }
        if (isGridTarget(context_))
        {
            const std::vector<int> session_ids = targetMarkerIds(session.context);
            const std::vector<int> current_ids = targetMarkerIds(context_);
            if (session.context.board_rows != context_.board_rows ||
                session.context.board_columns != context_.board_columns ||
                !near(
                    session.context.board_separation_m,
                    context_.board_separation_m, 1e-9) ||
                session_ids != current_ids)
            {
                const std::string message =
                    "Session board geometry/IDs differ from the current board configuration. "
                    "Restore board_rows, board_columns, board_separation, "
                    "board_first_marker_id/board_marker_ids, delete the session, or set "
                    "load_existing_session:=false.";
                RCLCPP_ERROR(this->get_logger(), "%s", message.c_str());
                calibration_message_ = message;
                return false;
            }
        }
        if (session.context.dictionary != context_.dictionary)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Session dictionary (%s) differs from current (%s); raw corners are still used.",
                session.context.dictionary.c_str(), context_.dictionary.c_str());
        }
        if (!isGridTarget(context_) &&
            session.context.marker_id != context_.marker_id)
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Session single-tag marker_id %d differs from current %d; "
                "object points are stored and still used.",
                session.context.marker_id, context_.marker_id);
        }

        samples_ = std::move(session.samples);
        intrinsics_ = std::move(session.intrinsics);
        intrinsics_valid_ = intrinsics_.valid();
        // An empty session carries no stored corners, so its intrinsics must not
        // block a live camera_info update.  Non-empty sessions are protected from
        // being mixed with a different image resolution.
        session_loaded_ = !samples_.empty();
        updateCoverage();
        acquisition_message_ = formatString("Loaded %zu samples from session", samples_.size());
        calibration_message_ = "Loaded session; press C to calibrate";
        RCLCPP_INFO(
            this->get_logger(),
            "Loaded session '%s': %zu samples, %s, coverage %s",
            session_path_.c_str(), samples_.size(),
            intrinsics_valid_ ? "intrinsics OK" : "no valid intrinsics",
            coverage_.ready ? "READY" : "NOT READY");
        return true;
    }

    bool CalibratorNode::saveSessionToDisk(bool verbose)
    {
        if (!intrinsics_valid_)
        {
            if (verbose)
            {
                acquisition_message_ = "Session not saved: camera intrinsics missing";
                RCLCPP_WARN(this->get_logger(), "%s", acquisition_message_.c_str());
            }
            return false;
        }
        SessionData session;
        session.format_version = 2;
        session.intrinsics = intrinsics_;
        session.context = context_;
        session.samples = samples_;
        std::string error;
        if (!saveSessionFile(session_path_, session, &error))
        {
            acquisition_message_ = "Session save failed: " + error;
            RCLCPP_ERROR(this->get_logger(), "%s", acquisition_message_.c_str());
            return false;
        }
        if (verbose)
        {
            acquisition_message_ = formatString("Session saved (%zu samples)", samples_.size());
            RCLCPP_INFO(
                this->get_logger(), "Session saved to %s",
                std::filesystem::absolute(session_path_).string().c_str());
        }
        return true;
    }

    bool CalibratorNode::saveCalibrationResult(bool verbose)
    {
        if (!result_valid_)
        {
            return false;
        }
        std::string error;
        if (!saveResultFiles(
            result_path_, urdf_snippet_path_, result_, context_, &error))
        {
            calibration_message_ = "Result save failed: " + error;
            RCLCPP_ERROR(this->get_logger(), "%s", calibration_message_.c_str());
            return false;
        }
        if (verbose)
        {
            RCLCPP_INFO(
                this->get_logger(),
                "Result saved to %s and %s",
                std::filesystem::absolute(result_path_).string().c_str(),
                std::filesystem::absolute(urdf_snippet_path_).string().c_str());
        }
        return true;
    }

    void CalibratorNode::imageCallback(const sensor_msgs::msg::Image::SharedPtr message)
    {
        cv_bridge::CvImagePtr cv_image;
        try
        {
            cv_image = cv_bridge::toCvCopy(message, sensor_msgs::image_encodings::BGR8);
        }
        catch (const cv_bridge::Exception& e)
        {
            RCLCPP_ERROR_THROTTLE(
                this->get_logger(), *this->get_clock(), 2000,
                "cv_bridge conversion failed: %s", e.what());
            return;
        }
        if (cv_image->image.empty())
        {
            return;
        }

        const int64_t now_ns = this->now().nanoseconds();
        cv::Mat gray;
        cv::cvtColor(cv_image->image, gray, cv::COLOR_BGR2GRAY);
        Detection detection = detectTarget(gray);
        GimbalSnapshot gimbal = gimbalSnapshot(now_ns);

        // Auto capture runs before the key handler.  Pressing C or A afterwards
        // takes effect for the next displayed frame and never invalidates a just
        // computed calibration in the same callback.
        autoCapture(detection, gimbal, message->header.stamp, now_ns);

        std::string block_reason;
        captureEligible(detection, gimbal, &block_reason);
        if (show_ui_)
        {
            renderAndShow(cv_image->image, detection, gimbal, now_ns, block_reason);
            int key = -1;
            try
            {
                key = cv::waitKey(1);
            }
            catch (const cv::Exception&)
            {
                key = -1;
            }
            if (key != -1)
            {
                handleKey(key, detection, gimbal, message->header.stamp, now_ns);
            }
        }
    }

    void CalibratorNode::handleKey(int key,
                                   const Detection& detection,
                                   const GimbalSnapshot& gimbal,
                                   const builtin_interfaces::msg::Time& image_stamp,
                                   int64_t now_ns)
    {
        const int normalized = (key >= 'A' && key <= 'Z') ? key - 'A' + 'a' : key;
        if (normalized == 27 || normalized == 'q')
        {
            if (auto_save_session_)
            {
                saveSessionToDisk(false);
            }
            if (result_valid_)
            {
                saveCalibrationResult(false);
            }
            RCLCPP_INFO(this->get_logger(), "Shutting down calibration session");
            rclcpp::shutdown();
            return;
        }
        if (normalized == ' ')
        {
            std::string reason;
            if (captureEligible(detection, gimbal, &reason))
            {
                addSample(detection, gimbal, image_stamp, now_ns);
            }
            else
            {
                acquisition_message_ = "Capture rejected: " + reason;
            }
            return;
        }
        if (normalized == 'a')
        {
            auto_capture_ = !auto_capture_;
            if (auto_capture_ && static_cast<int>(samples_.size()) >= max_samples_)
            {
                auto_capture_ = false;
                acquisition_message_ = "Auto capture not started: max samples reached";
            }
            else
            {
                acquisition_message_ = auto_capture_
                                           ? "Auto capture ON (stable, separated views are captured)"
                                           : "Auto capture OFF";
            }
            return;
        }
        if (normalized == 'c')
        {
            calibrate();
            return;
        }
        if (normalized == 'u')
        {
            undoLastSample();
            return;
        }
        if (normalized == 'r')
        {
            clearSamples();
            return;
        }
        if (normalized == 's')
        {
            const bool session_ok = saveSessionToDisk(true);
            const bool result_ok = !result_valid_ || saveCalibrationResult(true);
            if (session_ok && result_ok)
            {
                acquisition_message_ = result_valid_ ? "Saved session and calibration result" : "Saved session";
            }
        }
    }

    std::string CalibratorNode::targetDescription() const
    {
        if (isGridTarget(context_))
        {
            const std::vector<int> ids = targetMarkerIds(context_);
            std::ostringstream stream;
            if (isAprilGridTarget(context_))
            {
                const double tag_spacing =
                    context_.board_separation_m / context_.marker_size_m;
                stream << "aprilgrid " << context_.board_columns << " cols x "
                       << context_.board_rows << " rows, " << ids.size()
                       << " tags, tagSize " << context_.marker_size_m
                       << " m, tagSpacing " << tag_spacing << " (edge gap "
                       << context_.board_separation_m << " m), min visible "
                       << min_visible_markers_ << ", IDs [";
            }
            else
            {
                stream << "grid board " << context_.board_rows << " rows x "
                       << context_.board_columns << " columns, " << ids.size()
                       << " tags, marker " << context_.marker_size_m
                       << " m, edge gap " << context_.board_separation_m
                       << " m, min visible " << min_visible_markers_ << ", IDs [";
            }
            for (size_t i = 0; i < ids.size(); ++i)
            {
                if (i != 0)
                {
                    stream << ' ';
                }
                stream << ids[i];
            }
            stream << (isAprilGridTarget(context_) ?
                "] (row-major from bottom-left)" : "] (row-major from top-left)");
            return stream.str();
        }
        return formatString(
            "single AprilTag id %d, marker %.4f m", context_.marker_id,
            context_.marker_size_m);
    }

    std::string CalibratorNode::acquisitionStatusText() const
    {
        return acquisition_message_;
    }

    std::string CalibratorNode::calibrationStatusText() const
    {
        return calibration_message_;
    }

    void CalibratorNode::drawPlot(cv::Mat* canvas, const GimbalSnapshot& gimbal) const
    {
        const int x0 = 62;
        const int y0 = 838;
        const int x1 = 978;
        const int y1 = 974;
        const int plot_width = x1 - x0;
        const int plot_height = y1 - y0;

        putText(
            *canvas, 62, 820,
            "Samples: yaw (x) vs pitch (y), degrees relative to first sample",
            cv::Scalar(190, 195, 205), 0.42, 1, 900);
        if (samples_.empty() || coverage_.relative_yaw_deg.size() != samples_.size())
        {
            putText(
                *canvas, 400, 905, "No samples yet - move the gimbal and press [Space]",
                cv::Scalar(150, 155, 165), 0.48, 1, 600);
            return;
        }

        double max_abs_yaw = 0.0;
        double max_abs_pitch = 0.0;
        for (size_t i = 0; i < samples_.size(); ++i)
        {
            max_abs_yaw = std::max(max_abs_yaw, std::abs(coverage_.relative_yaw_deg[i]));
            max_abs_pitch = std::max(max_abs_pitch, std::abs(coverage_.relative_pitch_deg[i]));
        }
        if (gimbal.seen)
        {
            max_abs_yaw = std::max(
                max_abs_yaw,
                std::abs(wrapToPi(gimbal.yaw_joint - coverage_.reference_yaw) * kRadToDeg));
            max_abs_pitch = std::max(
                max_abs_pitch,
                std::abs((gimbal.pitch_joint - coverage_.reference_pitch) * kRadToDeg));
        }
        const double x_limit = std::max(
            {max_abs_yaw + 5.0, solver_options_.min_yaw_span_deg * 0.5 + 5.0, 10.0});
        const double y_limit = std::max(
            {max_abs_pitch + 5.0, solver_options_.min_pitch_span_deg * 0.5 + 5.0, 8.0});

        const double x_px_per_deg = plot_width / (2.0 * x_limit);
        const double y_px_per_deg = plot_height / (2.0 * y_limit);
        const double aspect = std::min(x_px_per_deg, y_px_per_deg);
        const double half_width_deg = 0.5 * plot_width / aspect;
        const double half_height_deg = 0.5 * plot_height / aspect;
        auto pixelX = [&](double yaw_deg)
        {
            return x0 + plot_width * 0.5 + yaw_deg * aspect;
        };
        auto pixelY = [&](double pitch_deg)
        {
            return y0 + plot_height * 0.5 - pitch_deg * aspect;
        };

        cv::rectangle(
            *canvas, cv::Point(x0, y0), cv::Point(x1, y1), cv::Scalar(70, 75, 86), 1);
        for (int i = -2; i <= 2; ++i)
        {
            const double frac = static_cast<double>(i) / 4.0;
            const int gx = x0 + static_cast<int>(plot_width * (0.5 + frac));
            const int gy = y0 + static_cast<int>(plot_height * (0.5 - frac));
            cv::line(*canvas, cv::Point(gx, y0), cv::Point(gx, y1),
                     cv::Scalar(55, 60, 70), 1);
            cv::line(*canvas, cv::Point(x0, gy), cv::Point(x1, gy),
                     cv::Scalar(55, 60, 70), 1);
            putText(
                *canvas, gx - 14, y1 + 17,
                formatScalar(frac * half_width_deg, 1), cv::Scalar(140, 145, 155), 0.38);
            if (i != 0)
            {
                putText(
                    *canvas, x0 - 38, gy + 5,
                    formatScalar(frac * half_height_deg, 1), cv::Scalar(140, 145, 155), 0.38);
            }
        }
        cv::line(*canvas, cv::Point(x0, pixelY(0.0)), cv::Point(x1, pixelY(0.0)),
                 cv::Scalar(95, 100, 112), 1);
        cv::line(*canvas, cv::Point(pixelX(0.0), y0), cv::Point(pixelX(0.0), y1),
                 cv::Scalar(95, 100, 112), 1);

        for (size_t i = 0; i < samples_.size(); ++i)
        {
            const double yaw = coverage_.relative_yaw_deg[i];
            const double pitch = coverage_.relative_pitch_deg[i];
            cv::Scalar color(80, 210, 110);
            if (result_valid_ && result_.per_view_rms_px.size() == samples_.size())
            {
                color = viewErrorColor(result_.per_view_rms_px[i]);
            }
            cv::circle(
                *canvas, cv::Point(static_cast<int>(pixelX(yaw)), static_cast<int>(pixelY(pitch))),
                4, color, cv::FILLED, cv::LINE_AA);
        }

        if (gimbal.seen)
        {
            const double current_yaw =
                wrapToPi(gimbal.yaw_joint - coverage_.reference_yaw) * kRadToDeg;
            const double current_pitch =
                (gimbal.pitch_joint - coverage_.reference_pitch) * kRadToDeg;
            const cv::Point current(
                static_cast<int>(pixelX(current_yaw)), static_cast<int>(pixelY(current_pitch)));
            if (current.x >= x0 && current.x <= x1 && current.y >= y0 && current.y <= y1)
            {
                cv::drawMarker(
                    *canvas, current, cv::Scalar(230, 210, 80), cv::MARKER_CROSS, 14, 2, cv::LINE_AA);
                putText(
                    *canvas, current.x + 8, current.y - 8, "current",
                    cv::Scalar(230, 210, 80), 0.38);
            }
        }

        putText(
            *canvas, 800, 818, "o captured   + current   color: reprojection RMS",
            cv::Scalar(140, 145, 155), 0.36, 1, 260);
    }

    void CalibratorNode::renderAndShow(const cv::Mat& bgr,
                                       const Detection& detection,
                                       const GimbalSnapshot& gimbal,
                                       int64_t now_ns,
                                       const std::string& capture_block_reason)
    {
        cv::Mat frame = bgr.clone();

        // Marker overlay.
        for (size_t i = 0; i < detection.detected_corners.size(); ++i)
        {
            if (detection.detected_corners[i].size() != 4)
            {
                continue;
            }
            const bool is_target =
                i < detection.detected_ids.size() && isTargetMarker(detection.detected_ids[i]);
            std::vector<cv::Point> points;
            for (const auto& point : detection.detected_corners[i])
            {
                points.emplace_back(cvRound(point.x), cvRound(point.y));
            }
            cv::polylines(
                frame, points, true, is_target ? cv::Scalar(80, 220, 120) : cv::Scalar(40, 180, 230),
                is_target ? 2 : 1, cv::LINE_AA);
            if (i < detection.detected_ids.size())
            {
                putText(
                    frame, detection.detected_corners[i][0].x, detection.detected_corners[i][0].y - 8,
                    formatString("ID %d", detection.detected_ids[i]),
                    is_target ? cv::Scalar(80, 220, 120) : cv::Scalar(40, 180, 230), 0.6, 2);
            }
        }
        if (detection.target_found && detection.pnp_ok && intrinsics_valid_)
        {
            cv::Mat rvec;
            cv::Mat tvec;
            poseToRvecTvec(detection.T_cam_target, &rvec, &tvec);
            const cv::Mat distortion =
                intrinsics_.distortion_coefficients.empty()
                    ? cv::Mat::zeros(1, 5, CV_64F)
                    : intrinsics_.distortion_coefficients;
            cv::drawFrameAxes(
                frame, intrinsics_.camera_matrix, distortion, rvec, tvec,
                target_axis_length_m_, 2);
            putText(
                frame, detection.target_corners[0].x + 12, detection.target_corners[0].y + 24,
                formatString(
                    "d=%.2f m  err=%.2f px", detection.T_cam_target.translation().norm(),
                    detection.reprojection_error_px),
                cv::Scalar(80, 220, 120), 0.55, 1);
        }

        // Status banner on the image.
        const bool ready = capture_block_reason.empty();
        const cv::Scalar banner_color = ready
                                            ? cv::Scalar(40, 125, 65)
                                            : (detection.target_found
                                                   ? cv::Scalar(35, 105, 150)
                                                   : cv::Scalar(45, 55, 130));
        const std::string banner_text = ready
                                            ? (auto_capture_
                                                   ? "AUTO CAPTURE ON - move to new angles"
                                                   : "READY - [Space] capture   [A] auto")
                                            : ("WAITING: " + capture_block_reason);
        const std::string banner_fitted = fitText(
            banner_text, frame.cols - 48, 0.62, 2);
        int baseline = 0;
        const cv::Size banner_size = cv::getTextSize(
            banner_fitted, cv::FONT_HERSHEY_SIMPLEX, 0.62, 2, &baseline);
        cv::rectangle(
            frame, cv::Point(14, 14),
            cv::Point(14 + banner_size.width + 24, 14 + banner_size.height + 22),
            banner_color, cv::FILLED);
        cv::putText(
            frame, banner_fitted, cv::Point(26, 14 + banner_size.height + 10),
            cv::FONT_HERSHEY_SIMPLEX, 0.62, cv::Scalar(245, 245, 245), 2, cv::LINE_AA);

        cv::Mat canvas(kCanvasHeight, kCanvasWidth, CV_8UC3, cv::Scalar(22, 23, 27));
        // Image panel, preserving aspect ratio and letterboxing.
        const double image_scale = std::min(
            static_cast<double>(kImagePanelWidth) / frame.cols,
            static_cast<double>(kImagePanelHeight) / frame.rows);
        cv::Mat resized;
        cv::resize(
            frame, resized,
            cv::Size(
                std::max(1, static_cast<int>(frame.cols * image_scale)),
                std::max(1, static_cast<int>(frame.rows * image_scale))),
            0, 0, cv::INTER_AREA);
        const int image_offset_x = (kImagePanelWidth - resized.cols) / 2;
        const int image_offset_y = (kImagePanelHeight - resized.rows) / 2;
        resized.copyTo(
            canvas(cv::Rect(
                image_offset_x, image_offset_y, resized.cols, resized.rows)));

        const cv::Scalar panel_bg(34, 36, 42);
        const cv::Scalar text_color(225, 228, 235);
        const cv::Scalar dim_color(150, 156, 168);
        const cv::Scalar green(80, 210, 110);
        const cv::Scalar amber(60, 180, 240);
        const cv::Scalar red(75, 75, 235);
        const cv::Scalar cyan(225, 205, 75);

        cv::rectangle(
            canvas, cv::Point(kPanelX, 0), cv::Point(kCanvasWidth, kCanvasHeight),
            panel_bg, cv::FILLED);
        cv::rectangle(
            canvas, cv::Point(0, kPlotTop), cv::Point(kImagePanelWidth, kCanvasHeight),
            cv::Scalar(26, 28, 34), cv::FILLED);
        cv::line(
            canvas, cv::Point(kPanelX, 0), cv::Point(kPanelX, kCanvasHeight),
            cv::Scalar(80, 85, 98), 1);
        cv::line(
            canvas, cv::Point(0, kImagePanelHeight),
            cv::Point(kImagePanelWidth, kImagePanelHeight), cv::Scalar(80, 85, 98), 1);

        const int tx = kPanelX + 18;
        const int max_text_width = kPanelWidth - 36;
        putText(
            canvas, tx, 30, "GIMBAL CAMERA HAND-EYE CALIBRATION", text_color, 0.58, 2,
            max_text_width);
        putText(
            canvas, tx, 54,
            formatString(
                "base %s | yaw(Z) -> pitch(Y) -> camera | pitch->cam optical",
                context_.base_frame.c_str()),
            dim_color, 0.40, 1, max_text_width);
        drawSeparator(canvas, tx, kPanelX + kPanelWidth - 18, 68);

        putText(canvas, tx, 92, "GIMBAL FEED", dim_color, 0.42, 1, max_text_width);
        if (gimbal.seen)
        {
            putText(
                canvas, tx, 116,
                formatString(
                    "yaw %+7.2f deg   pitch %+7.2f deg",
                    gimbal.yaw_joint * kRadToDeg, gimbal.pitch_joint * kRadToDeg),
                text_color, 0.48, 1, max_text_width);
            cv::Scalar state_color = gimbal.stable ? green : (gimbal.fresh ? amber : red);
            const char* state_text = !gimbal.fresh ? "STALE" : (gimbal.stable ? "STABLE" : "MOVING");
            putText(
                canvas, tx, 140,
                formatString(
                    "feed age %.0f ms   [%s]   stability window %.2f s",
                    gimbal.age_ms, state_text, stable_window_sec_),
                state_color, 0.42, 1, max_text_width);
        }
        else
        {
            putText(
                canvas, tx, 116, "No GimbalFeed received on " + gimbal_feed_topic_,
                red, 0.44, 1, max_text_width);
            putText(
                canvas, tx, 140, "Check the serial driver and topic name",
                dim_color, 0.42, 1, max_text_width);
        }

        putText(
            canvas, tx, 166,
            isAprilGridTarget(context_) ? "APRILGRID TARGET" :
            (isBoardTarget(context_) ? "APRILTAG BOARD TARGET" : "APRILTAG TARGET"),
            dim_color, 0.42, 1, max_text_width);
        if (detection.target_found && detection.pnp_ok)
        {
            const bool target_ok =
                detection.area_px >= min_marker_area_px_ &&
                detection.reprojection_error_px <= max_reprojection_error_px_;
            if (isGridTarget(context_))
            {
                putText(
                    canvas, tx, 190,
                    formatString(
                        "tags %d/%d  dist %.2f m",
                        detection.visible_markers, detection.expected_markers,
                        detection.T_cam_target.translation().norm()),
                    target_ok ? green : amber, 0.44, 1, max_text_width);
                putText(
                    canvas, tx, 214,
                    formatString(
                        "err %.2f px  min area %.0f px^2 [%s]",
                        detection.reprojection_error_px, detection.area_px,
                        target_ok ? "OK" : "CHECK"),
                    target_ok ? text_color : amber, 0.40, 1, max_text_width);
            }
            else
            {
                putText(
                    canvas, tx, 190,
                    formatString(
                        "id %d   dist %.2f m   PnP err %.2f px",
                        context_.marker_id, detection.T_cam_target.translation().norm(),
                        detection.reprojection_error_px),
                    target_ok ? green : amber, 0.44, 1, max_text_width);
                putText(
                    canvas, tx, 214,
                    formatString(
                        "area %.1f px^2 (min %.0f)   [%s]",
                        detection.area_px, min_marker_area_px_, target_ok ? "OK" : "CHECK"),
                    target_ok ? text_color : amber, 0.42, 1, max_text_width);
            }
        }
        else
        {
            if (isGridTarget(context_))
            {
                putText(
                    canvas, tx, 190,
                    formatString(
                        isAprilGridTarget(context_) ?
                        "aprilgrid %dx%d, %d expected IDs" :
                        "grid board %dx%d, %d expected IDs",
                        isAprilGridTarget(context_) ? context_.board_columns :
                        context_.board_rows,
                        isAprilGridTarget(context_) ? context_.board_rows :
                        context_.board_columns,
                        expected_markers_),
                    dim_color, 0.42, 1, max_text_width);
            }
            else
            {
                putText(
                    canvas, tx, 190,
                    formatString("Expected tag id %d", context_.marker_id),
                    red, 0.42, 1, max_text_width);
            }
            putText(
                canvas, tx, 214,
                detection.note.empty() ? "Target not detected" : detection.note,
                detection.target_found ? amber : dim_color, 0.38, 1, max_text_width);
        }
        drawSeparator(canvas, tx, kPanelX + kPanelWidth - 18, 230);

        putText(canvas, tx, 254, "SAMPLES / COVERAGE", dim_color, 0.42, 1, max_text_width);
        putText(
            canvas, tx, 278,
            formatString("%zu / %d samples", samples_.size(), max_samples_),
            text_color, 0.48, 1, max_text_width);
        putText(
            canvas, tx, 302,
            coverage_.ready ? "COVERAGE READY - press C to calibrate" : "COVERAGE NEEDS MORE DATA",
            coverage_.ready ? green : amber, 0.46, 1, max_text_width);
        putText(
            canvas, tx, 326,
            formatString(
                "yaw span %5.1f / %4.1f deg    pitch %5.1f / %4.1f deg",
                coverage_.yaw_span_deg, solver_options_.min_yaw_span_deg,
                coverage_.pitch_span_deg, solver_options_.min_pitch_span_deg),
            text_color, 0.42, 1, max_text_width);
        putText(
            canvas, tx, 350,
            formatString(
                "grid cells %d / %d    2D spread %.2f",
                coverage_.grid_cells, solver_options_.min_grid_cells, coverage_.spread_ratio),
            text_color, 0.42, 1, max_text_width);
        if (!coverage_.ready && !coverage_.issues.empty())
        {
            putText(
                canvas, tx, 370, "Next: " + coverage_.issues.front(),
                amber, 0.40, 1, max_text_width);
        }
        drawSeparator(canvas, tx, kPanelX + kPanelWidth - 18, 386);

        putText(canvas, tx, 410, "ACQUISITION", dim_color, 0.42, 1, max_text_width);
        putText(
            canvas, tx, 434,
            auto_capture_ ? "Auto capture: ON (stable + separated views)" : "Auto capture: OFF   [A] toggle",
            auto_capture_ ? green : text_color, 0.42, 1, max_text_width);
        putText(
            canvas, tx, 458, "Last: " + acquisitionStatusText(),
            dim_color, 0.40, 1, max_text_width);
        putText(
            canvas, tx, 482,
            capture_block_reason.empty() ? "Current frame: READY" : "Current frame: " + capture_block_reason,
            capture_block_reason.empty() ? green : amber, 0.40, 1, max_text_width);
        drawSeparator(canvas, tx, kPanelX + kPanelWidth - 18, 498);

        putText(canvas, tx, 522, "CALIBRATION", dim_color, 0.42, 1, max_text_width);
        if (result_valid_)
        {
            putText(
                canvas, tx, 546,
                result_.quality_ok ? "Status: GOOD (coverage + reprojection checks)" : "Status: CHECK DATA - see log",
                result_.quality_ok ? green : amber, 0.42, 1, max_text_width);
            putText(
                canvas, tx, 570,
                formatString(
                    "RMS %.3f px   max %.3f px   inlier views %d/%d",
                    result_.rms_px, result_.max_px, result_.inlier_views, result_.sample_count),
                text_color, 0.42, 1, max_text_width);
            putText(
                canvas, tx, 594,
                "T_pitch_camera_optical: t " +
                vecString(result_.T_pitch_camera_optical.translation(), 4) + " m",
                text_color, 0.40, 1, max_text_width);
            putText(
                canvas, tx, 618,
                "rpy " + vecString(poseRpyDeg(result_.T_pitch_camera_optical), 2) + " deg",
                text_color, 0.40, 1, max_text_width);
            putText(
                canvas, tx, 642,
                "URDF camera_joint: xyz " +
                vecString(result_.T_pitch_camera_link.translation(), 5) + " m",
                text_color, 0.40, 1, max_text_width);
            const Eigen::Vector3d rpy_rad = poseRpyDeg(result_.T_pitch_camera_link) * kDegToRad;
            putText(
                canvas, tx, 666,
                "rpy " + vecString(rpy_rad, 5) + " rad",
                text_color, 0.40, 1, max_text_width);
            putText(
                canvas, tx, 690,
                "sigma_t " + vecString(result_.x_translation_std_m * 1000.0, 2) +
                " mm   sigma_r " + vecString(result_.x_rotation_std_deg, 2) + " deg",
                dim_color, 0.38, 1, max_text_width);
            putText(
                canvas, tx, 714,
                formatString(
                    "condition number %.2g   (smaller is better)", result_.condition_number),
                dim_color, 0.38, 1, max_text_width);
            putText(
                canvas, tx, 738,
                result_.message,
                result_.quality_ok ? dim_color : amber, 0.36, 1, max_text_width);
        }
        else
        {
            putText(
                canvas, tx, 546, "Status: not calibrated yet",
                dim_color, 0.44, 1, max_text_width);
            putText(
                canvas, tx, 570, calibrationStatusText(),
                amber, 0.40, 1, max_text_width);
        }
        drawSeparator(canvas, tx, kPanelX + kPanelWidth - 18, 756);

        putText(canvas, tx, 780, "KEYS", dim_color, 0.42, 1, max_text_width);
        putText(
            canvas, tx, 804, "[Space] capture   [A] auto capture   [C] calibrate",
            text_color, 0.42, 1, max_text_width);
        putText(
            canvas, tx, 828, "[U] undo   [R] clear samples   [S] save   [Q] quit",
            text_color, 0.42, 1, max_text_width);
        putText(
            canvas, tx, 856, "Keep the AprilTag fixed and fully visible.",
            dim_color, 0.40, 1, max_text_width);
        putText(
            canvas, tx, 880, "Vary BOTH yaw and pitch; capture only while stable.",
            dim_color, 0.40, 1, max_text_width);
        putText(
            canvas, tx, 904, "GimbalFeed has no timestamp: stable views matter.",
            dim_color, 0.40, 1, max_text_width);
        putText(
            canvas, tx, 932, "Session: " + std::filesystem::path(session_path_).filename().string(),
            dim_color, 0.40, 1, max_text_width);
        putText(
            canvas, tx, 956, "Result: " + std::filesystem::path(result_path_).filename().string(),
            dim_color, 0.40, 1, max_text_width);
        if (result_valid_)
        {
            putText(
                canvas, tx, 980, "URDF snippet: " +
                std::filesystem::path(urdf_snippet_path_).filename().string(),
                dim_color, 0.40, 1, max_text_width);
        }

        drawPlot(&canvas, gimbal);
        cv::rectangle(
            canvas, cv::Point(0, 0), cv::Point(kCanvasWidth - 1, kCanvasHeight - 1),
            cv::Scalar(80, 85, 98), 1);
        cv::imshow(window_name_, canvas);
        (void)now_ns;
    }
} // namespace gimbal_handeye_calibration
