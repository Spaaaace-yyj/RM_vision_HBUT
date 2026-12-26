#pragma once

#include <auto_aim_interfaces/msg/gimbal_feed.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>

#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "gimbal_handeye_calibration/apriltag_detector.hpp"
#include "gimbal_handeye_calibration/handeye_solver.hpp"
#include "gimbal_handeye_calibration/session_io.hpp"

namespace gimbal_handeye_calibration
{

class CalibratorNode : public rclcpp::Node
{
public:
  explicit CalibratorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~CalibratorNode() override;

private:
  struct GimbalAngle
  {
    int64_t stamp_ns = 0;
    double yaw = 0.0;
    double pitch = 0.0;
  };

  struct GimbalSnapshot
  {
    bool seen = false;
    bool fresh = false;
    bool stable = false;
    double age_ms = 0.0;
    double yaw_feed = 0.0;
    double pitch_feed = 0.0;
    double yaw_joint = 0.0;
    double pitch_joint = 0.0;
  };

  struct Detection
  {
    bool target_found = false;
    bool visible_enough = false;
    bool pnp_ok = false;
    int visible_markers = 0;
    int expected_markers = 0;
    std::vector<int> visible_target_ids;
    std::vector<std::vector<cv::Point2f>> detected_corners;
    std::vector<int> detected_ids;
    // Concatenated corners/object points of all visible target markers.
    std::vector<cv::Point2f> target_corners;
    std::vector<cv::Point3f> target_object_points;
    Pose T_cam_target = Pose::Identity();
    double reprojection_error_px = 0.0;
    // Minimum per-marker area among visible target markers.
    double area_px = 0.0;
    double total_area_px = 0.0;
    std::string note;
  };

  void declareParameters();
  void createSubscriptions();
  bool loadSessionFromDisk();
  bool saveSessionToDisk(bool verbose);
  bool saveCalibrationResult(bool verbose);
  void setupDetector();
  void setupUi();

  void imageCallback(const sensor_msgs::msg::Image::SharedPtr message);
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr message);
  void gimbalFeedCallback(const auto_aim_interfaces::msg::GimbalFeed::SharedPtr message);

  Detection detectTarget(const cv::Mat & gray);
  bool isTargetMarker(int id) const;
  GimbalSnapshot gimbalSnapshot(int64_t now_ns) const;
  bool captureEligible(const Detection & detection,
                       const GimbalSnapshot & gimbal,
                       std::string * reason) const;
  bool tooCloseToExistingSample(const GimbalSnapshot & gimbal) const;
  void addSample(const Detection & detection,
                 const GimbalSnapshot & gimbal,
                 const builtin_interfaces::msg::Time & image_stamp,
                 int64_t now_ns);
  void autoCapture(const Detection & detection,
                   const GimbalSnapshot & gimbal,
                   const builtin_interfaces::msg::Time & image_stamp,
                   int64_t now_ns);
  void calibrate();
  void undoLastSample();
  void clearSamples();
  void invalidateResult();
  void updateCoverage();

  void handleKey(int key,
                 const Detection & detection,
                 const GimbalSnapshot & gimbal,
                 const builtin_interfaces::msg::Time & image_stamp,
                 int64_t now_ns);

  void renderAndShow(const cv::Mat & bgr,
                     const Detection & detection,
                     const GimbalSnapshot & gimbal,
                     int64_t now_ns,
                     const std::string & capture_block_reason);
  void drawPlot(cv::Mat * canvas, const GimbalSnapshot & gimbal) const;
  std::string acquisitionStatusText() const;
  std::string calibrationStatusText() const;
  std::string targetDescription() const;

  // Parameters and runtime configuration.
  std::string image_topic_;
  std::string camera_info_topic_;
  std::string gimbal_feed_topic_;
  std::string output_dir_;
  std::string session_path_;
  std::string result_path_;
  std::string urdf_snippet_path_;
  std::string window_name_;
  bool load_existing_session_ = true;
  bool auto_save_session_ = true;
  bool auto_capture_on_start_ = false;
  bool show_ui_ = true;
  bool auto_capture_ = false;
  bool corner_refinement_ = true;

  double min_marker_area_px_ = 400.0;
  double max_reprojection_error_px_ = 2.0;
  double max_gimbal_age_sec_ = 0.2;
  double stable_window_sec_ = 0.5;
  double stable_angle_tol_deg_ = 0.4;
  double min_auto_capture_interval_sec_ = 0.5;
  double min_sample_separation_deg_ = 3.0;
  int max_samples_ = 60;
  int min_visible_board_markers_ = 2;

  CalibrationContext context_;
  SolverOptions solver_options_;
  CameraIntrinsics intrinsics_;
  bool intrinsics_valid_ = false;
  bool live_camera_info_ready_ = false;
  bool session_loaded_ = false;

  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  AprilTagDetector apriltag_detector_;
  cv::Ptr<cv::aruco::DetectorParameters> detector_parameters_;
  HandEyeSolver solver_;

  // Target layout resolved from context_ once at startup.
  std::vector<int> target_marker_ids_;
  std::map<int, std::vector<cv::Point3f>> target_marker_object_points_;
  int expected_markers_ = 0;
  int min_visible_markers_ = 1;
  double board_width_m_ = 0.0;
  double board_height_m_ = 0.0;
  double target_axis_length_m_ = 0.05;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_subscription_;
  rclcpp::Subscription<auto_aim_interfaces::msg::GimbalFeed>::SharedPtr gimbal_subscription_;

  mutable std::mutex gimbal_mutex_;
  std::deque<GimbalAngle> gimbal_history_;
  int64_t latest_gimbal_stamp_ns_ = 0;
  double latest_yaw_feed_ = 0.0;
  double latest_pitch_feed_ = 0.0;
  double latest_yaw_joint_ = 0.0;
  double latest_pitch_joint_ = 0.0;

  std::vector<Observation> samples_;
  Coverage coverage_;
  CalibrationResult result_;
  bool result_valid_ = false;
  int64_t last_capture_time_ns_ = 0;
  std::string acquisition_message_ = "No samples captured yet";
  std::string calibration_message_ = "Not calibrated yet";
};

}  // namespace gimbal_handeye_calibration
