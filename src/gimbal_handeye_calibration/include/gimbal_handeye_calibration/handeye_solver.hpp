#pragma once

#include <Eigen/Geometry>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <string>
#include <vector>

namespace gimbal_handeye_calibration
{

using Pose = Eigen::Isometry3d;

struct CameraIntrinsics
{
  cv::Mat camera_matrix;
  cv::Mat distortion_coefficients;
  int width = 0;
  int height = 0;

  bool valid() const;
};

struct Observation
{
  // Image header stamp (seconds).  GimbalFeed has no header, so the gimbal
  // angles are matched against the image at capture time, see README.
  double stamp = 0.0;
  // Effective URDF joint angles (radians), already sign/offset corrected.
  double yaw = 0.0;
  double pitch = 0.0;
  // Raw values from GimbalFeed, kept for diagnostics.
  double yaw_feed = 0.0;
  double pitch_feed = 0.0;
  // AprilTag corners and their coordinates in the target frame.  A single tag
  // has 4 points; a grid board has 4 points for every visible marker.
  std::vector<cv::Point2f> image_points;
  std::vector<cv::Point3f> object_points;
  // Visible marker IDs, in groups of 4 image/object points.  Diagnostics and
  // session readability only.
  std::vector<int> marker_ids;
  double pnp_reprojection_error_px = 0.0;
};

struct SolverOptions
{
  int min_samples = 12;
  double min_yaw_span_deg = 20.0;
  double min_pitch_span_deg = 15.0;
  int min_grid_cells = 4;
  double grid_yaw_deg = 15.0;
  double grid_pitch_deg = 10.0;
  double huber_delta_px = 2.0;
  double inlier_threshold_px = 3.0;
  double max_rms_px = 2.0;
  int max_iterations = 60;
};

struct Coverage
{
  bool ready = false;
  int sample_count = 0;
  int grid_cells = 0;
  double yaw_span_deg = 0.0;
  double pitch_span_deg = 0.0;
  // sqrt(min_eigenvalue / max_eigenvalue) of the yaw/pitch angle spread.
  double spread_ratio = 0.0;
  double reference_yaw = 0.0;
  double reference_pitch = 0.0;
  std::vector<double> relative_yaw_deg;
  std::vector<double> relative_pitch_deg;
  std::vector<std::string> issues;
};

struct CalibrationResult
{
  bool success = false;
  bool quality_ok = false;
  std::string message;

  Pose T_pitch_camera_optical = Pose::Identity();
  Pose T_pitch_camera_link = Pose::Identity();
  // Fixed target in base frame.  For single mode the target is one tag; for
  // board mode it is the grid board frame (see makeBoardMarkerObjectPoints).
  Pose T_base_target = Pose::Identity();

  double marker_size_m = 0.0;
  int sample_count = 0;

  int inlier_views = 0;
  int inlier_corners = 0;
  int total_corners = 0;

  double rms_px = 0.0;
  double max_px = 0.0;
  std::vector<double> per_view_rms_px;
  std::vector<double> per_view_max_px;

  double condition_number = 0.0;
  Eigen::Vector3d x_rotation_std_deg = Eigen::Vector3d::Zero();
  Eigen::Vector3d x_translation_std_m = Eigen::Vector3d::Zero();

  Coverage coverage;
};

struct CalibrationContext
{
  std::string base_frame = "odom";
  std::string pitch_frame = "pitch_link";
  std::string camera_link_frame = "camera_link";
  std::string camera_optical_frame = "camera_optical_frame";

  std::string dictionary = "DICT_APRILTAG_36h11";

  // "single"   : one AprilTag.
  // "board"    : OpenCV GridBoard-style planar grid (IDs row-major from TOP-LEFT,
  //              board_separation_m is a gap in meters).
  // "aprilgrid": Kalibr AprilGrid-style planar grid (IDs row-major from
  //              BOTTOM-LEFT, board_separation_m = tagSize * tagSpacing).
  std::string target_type = "aprilgrid";

  // Single-tag mode: marker_id and marker_size_m.
  // Board mode: marker_size_m is the side length of each marker.
  int marker_id = 0;
  double marker_size_m = 0.1;

  // Grid geometry.  For target_type "board" these are the user-facing board
  // parameters.  For "aprilgrid" they are derived from tagRows/tagCols/tagSize/
  // tagSpacing by the node: board_rows=tagRows, board_columns=tagCols,
  // marker_size_m=tagSize, board_separation_m=tagSize*tagSpacing.
  // board_separation_m is always the gap between adjacent marker edges.
  int board_rows = 3;
  int board_columns = 3;
  double board_separation_m = 0.02;
  int board_first_marker_id = 0;
  // Optional explicit row-major ID list.  When non-empty it must contain
  // board_rows * board_columns unique IDs and overrides board_first_marker_id.
  std::vector<int> board_marker_ids;

  // GimbalFeed -> URDF joint angle mapping:
  // joint = sign * feed + offset.
  double yaw_sign = -1.0;
  double pitch_sign = -1.0;
  double yaw_offset_deg = 0.0;
  double pitch_offset_deg = 0.0;

  // Fixed transform camera_link -> camera_optical_frame, URDF rpy in degrees.
  std::vector<double> camera_link_to_optical_rpy_deg = {-90.0, 0.0, -90.0};
};

// Wrap an angle to [-pi, pi).
double wrapToPi(double angle);

// Fixed-axis roll/pitch/yaw, i.e. R = Rz(yaw) * Ry(pitch) * Rx(roll).
Pose poseFromRpyDeg(double roll_deg, double pitch_deg, double yaw_deg,
                    const Eigen::Vector3d & translation);
Eigen::Vector3d rotationToRpyDeg(const Eigen::Matrix3d & rotation);
Eigen::Vector3d poseRpyDeg(const Pose & pose);

Pose poseFromRzRy(double yaw, double pitch);
// Single-tag object points in the tag frame:
//   0: (-s/2, +s/2, 0), 1: (+s/2, +s/2, 0),
//   2: (+s/2, -s/2, 0), 3: (-s/2, -s/2, 0).
std::vector<cv::Point3f> makeMarkerObjectPoints(double marker_size_m);

// --- Target/board helpers -------------------------------------------------
bool validateTargetContext(const CalibrationContext & context, std::string * error);
bool isBoardTarget(const CalibrationContext & context);
bool isAprilGridTarget(const CalibrationContext & context);
bool isGridTarget(const CalibrationContext & context);
// IDs of all markers expected on the target, in row-major top-left order.
std::vector<int> targetMarkerIds(const CalibrationContext & context);
// Object points of one marker in the target/board frame.  The board frame has
// its origin at the bottom-left outer corner of the grid, x to the right, y up,
// z out of the board.  "board" IDs are row-major from the TOP-LEFT; "aprilgrid"
// IDs are row-major from the BOTTOM-LEFT (Kalibr convention).
bool targetMarkerObjectPoints(const CalibrationContext & context,
                              int marker_id,
                              std::vector<cv::Point3f> * points);
std::vector<cv::Point3f> makeBoardMarkerObjectPoints(int row,
                                                     int column,
                                                     int rows,
                                                     int columns,
                                                     double marker_size_m,
                                                     double separation_m);

// Generic planar-target PnP.  square_marker uses SOLVEPNP_IPPE_SQUARE for a
// single four-corner tag; otherwise SOLVEPNP_IPPE is used for the planar board.
bool solvePlanarTargetPose(const std::vector<cv::Point2f> & image_points,
                           const std::vector<cv::Point3f> & object_points,
                           const CameraIntrinsics & intrinsics,
                           bool square_marker,
                           Pose * T_cam_target,
                           double * reprojection_rms_px);

// Convenience wrapper for one AprilTag.
bool solveTagPose(const std::vector<cv::Point2f> & image_points,
                  double marker_size_m,
                  const CameraIntrinsics & intrinsics,
                  Pose * T_cam_tag,
                  double * reprojection_rms_px);

class HandEyeSolver
{
public:
  explicit HandEyeSolver(const SolverOptions & options = SolverOptions());

  Coverage evaluateCoverage(const std::vector<Observation> & observations) const;

  // Solves T_pitch_camera_optical and T_base_target jointly by minimizing
  // target corner reprojection errors over all observations.
  CalibrationResult solve(const std::vector<Observation> & observations,
                          const CameraIntrinsics & intrinsics,
                          const CalibrationContext & context) const;

private:
  SolverOptions options_;
};

}  // namespace gimbal_handeye_calibration
