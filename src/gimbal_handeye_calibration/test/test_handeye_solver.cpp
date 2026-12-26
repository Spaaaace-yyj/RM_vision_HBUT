#include <gtest/gtest.h>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "gimbal_handeye_calibration/handeye_solver.hpp"

namespace ghc = gimbal_handeye_calibration;

namespace
{
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

ghc::CameraIntrinsics makeIntrinsics()
{
  ghc::CameraIntrinsics intrinsics;
  intrinsics.width = 1280;
  intrinsics.height = 1024;
  intrinsics.camera_matrix = (cv::Mat_<double>(3, 3) <<
    1100.0, 0.0, 640.0,
    0.0, 1100.0, 512.0,
    0.0, 0.0, 1.0);
  intrinsics.distortion_coefficients = cv::Mat::zeros(1, 5, CV_64F);
  return intrinsics;
}

bool project(const ghc::Pose & pose,
             const std::vector<cv::Point3f> & object_points,
             const ghc::CameraIntrinsics & intrinsics,
             std::vector<cv::Point2f> * image_points)
{
  cv::Mat rotation(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      rotation.at<double>(r, c) = pose.linear()(r, c);
    }
  }
  cv::Mat rvec;
  cv::Rodrigues(rotation, rvec);
  cv::Mat tvec(3, 1, CV_64F);
  tvec.at<double>(0) = pose.translation().x();
  tvec.at<double>(1) = pose.translation().y();
  tvec.at<double>(2) = pose.translation().z();
  cv::projectPoints(
    object_points, rvec, tvec, intrinsics.camera_matrix,
    intrinsics.distortion_coefficients, *image_points);
  return image_points->size() == object_points.size();
}

double rotationErrorDeg(const Eigen::Matrix3d & a, const Eigen::Matrix3d & b)
{
  const double cosine = std::clamp(
    (a.transpose() * b).trace() * 0.5 - 0.5, -1.0, 1.0);
  return std::acos(cosine) * kRadToDeg;
}

ghc::Pose truePitchCameraLink()
{
  return ghc::poseFromRpyDeg(3.0, -2.0, 5.0, Eigen::Vector3d(0.04, -0.015, 0.09));
}

ghc::Pose truePitchCameraOptical()
{
  const ghc::Pose link_optical =
    ghc::poseFromRpyDeg(-90.0, 0.0, -90.0, Eigen::Vector3d::Zero());
  return truePitchCameraLink() * link_optical;
}

ghc::CalibrationContext context()
{
  ghc::CalibrationContext context;
  context.target_type = "single";
  context.marker_size_m = 0.12;
  context.camera_link_to_optical_rpy_deg = {-90.0, 0.0, -90.0};
  context.base_frame = "odom";
  context.pitch_frame = "pitch_link";
  context.camera_link_frame = "camera_link";
  context.camera_optical_frame = "camera_optical_frame";
  return context;
}

std::vector<ghc::Observation> makeObservations(const ghc::CameraIntrinsics & intrinsics,
                                               double noise_std_px)
{
  const ghc::Pose true_optical = truePitchCameraOptical();
  // Pose of the target at the zero gimbal pose.  It is placed in front of the
  // camera and then held fixed in the base frame for all gimbal motions.
  const ghc::Pose T_cam_tag_at_zero =
    ghc::poseFromRpyDeg(8.0, -6.0, 4.0, Eigen::Vector3d(0.0, 0.0, 0.95));
  const ghc::Pose T_base_tag = true_optical * T_cam_tag_at_zero;
  const auto object_points = ghc::makeMarkerObjectPoints(0.12);

  std::mt19937 generator(42);
  std::normal_distribution<double> noise(0.0, noise_std_px);

  std::vector<ghc::Observation> observations;
  const std::vector<double> yaw_deg = {-18.0, -9.0, 0.0, 9.0, 18.0};
  const std::vector<double> pitch_deg = {-8.0, -3.0, 2.0, 7.0};
  for (const double yaw_deg_value : yaw_deg) {
    for (const double pitch_deg_value : pitch_deg) {
      const double yaw = yaw_deg_value * kDegToRad;
      const double pitch = pitch_deg_value * kDegToRad;
      const ghc::Pose base_from_pitch = ghc::poseFromRzRy(yaw, pitch);
      const ghc::Pose cam_from_tag =
        (base_from_pitch * true_optical).inverse() * T_base_tag;
      std::vector<cv::Point2f> image_points;
      if (!project(cam_from_tag, object_points, intrinsics, &image_points)) {
        continue;
      }
      ghc::Observation observation;
      observation.yaw = yaw;
      observation.pitch = pitch;
      observation.yaw_feed = yaw;
      observation.pitch_feed = pitch;
      observation.object_points = object_points;
      observation.marker_ids = {context().marker_id};
      observation.image_points.resize(image_points.size());
      for (size_t i = 0; i < image_points.size(); ++i) {
        observation.image_points[i] = cv::Point2f(
          static_cast<float>(image_points[i].x + noise(generator)),
          static_cast<float>(image_points[i].y + noise(generator)));
      }
      observations.push_back(observation);
    }
  }
  return observations;
}

ghc::CalibrationContext boardContext()
{
  ghc::CalibrationContext context;
  context.target_type = "board";
  context.marker_size_m = 0.12;
  context.board_rows = 3;
  context.board_columns = 3;
  context.board_separation_m = 0.02;
  context.board_first_marker_id = 0;
  context.camera_link_to_optical_rpy_deg = {-90.0, 0.0, -90.0};
  context.base_frame = "odom";
  context.pitch_frame = "pitch_link";
  context.camera_link_frame = "camera_link";
  context.camera_optical_frame = "camera_optical_frame";
  return context;
}

ghc::CalibrationContext aprilGridContext()
{
  ghc::CalibrationContext context;
  context.target_type = "aprilgrid";
  context.marker_size_m = 0.035;
  context.board_columns = 9;
  context.board_rows = 5;
  context.board_separation_m = 0.035 * 0.3;
  context.board_first_marker_id = 0;
  context.camera_link_to_optical_rpy_deg = {-90.0, 0.0, -90.0};
  context.base_frame = "odom";
  context.pitch_frame = "pitch_link";
  context.camera_link_frame = "camera_link";
  context.camera_optical_frame = "camera_optical_frame";
  return context;
}

std::vector<ghc::Observation> makeBoardObservations(
  const ghc::CameraIntrinsics & intrinsics,
  const ghc::CalibrationContext & board_context,
  double noise_std_px)
{
  const ghc::Pose true_optical = truePitchCameraOptical();
  const double board_width = board_context.board_columns * board_context.marker_size_m +
    (board_context.board_columns - 1) * board_context.board_separation_m;
  const double board_height = board_context.board_rows * board_context.marker_size_m +
    (board_context.board_rows - 1) * board_context.board_separation_m;
  const ghc::Pose T_cam_board_at_zero = ghc::poseFromRpyDeg(
    5.0, -4.0, 2.0,
    Eigen::Vector3d(-board_width * 0.5, -board_height * 0.5, 0.95));
  const ghc::Pose T_base_target = true_optical * T_cam_board_at_zero;

  std::mt19937 generator(123);
  std::normal_distribution<double> noise(0.0, noise_std_px);
  std::vector<ghc::Observation> observations;
  const std::vector<double> yaw_deg = {-18.0, -9.0, 0.0, 9.0, 18.0};
  const std::vector<double> pitch_deg = {-8.0, -3.0, 2.0, 7.0};
  for (const double yaw_deg_value : yaw_deg) {
    for (const double pitch_deg_value : pitch_deg) {
      const double yaw = yaw_deg_value * kDegToRad;
      const double pitch = pitch_deg_value * kDegToRad;
      const ghc::Pose base_from_pitch = ghc::poseFromRzRy(yaw, pitch);
      const ghc::Pose cam_from_board =
        (base_from_pitch * true_optical).inverse() * T_base_target;

      ghc::Observation observation;
      observation.yaw = yaw;
      observation.pitch = pitch;
      observation.yaw_feed = yaw;
      observation.pitch_feed = pitch;
      for (const int id : ghc::targetMarkerIds(board_context)) {
        std::vector<cv::Point3f> object_points;
        if (!ghc::targetMarkerObjectPoints(board_context, id, &object_points)) {
          continue;
        }
        std::vector<cv::Point2f> image_points;
        if (!project(cam_from_board, object_points, intrinsics, &image_points)) {
          continue;
        }
        observation.marker_ids.push_back(id);
        for (size_t i = 0; i < image_points.size(); ++i) {
          observation.object_points.push_back(object_points[i]);
          observation.image_points.emplace_back(
            static_cast<float>(image_points[i].x + noise(generator)),
            static_cast<float>(image_points[i].y + noise(generator)));
        }
      }
      observations.push_back(observation);
    }
  }
  return observations;
}

}  // namespace

TEST(HandEyeSolverTest, RpyRoundTrip)
{
  const ghc::Pose pose =
    ghc::poseFromRpyDeg(12.0, -20.0, 31.0, Eigen::Vector3d(0.1, -0.2, 0.3));
  const Eigen::Vector3d rpy = ghc::rotationToRpyDeg(pose.linear());
  EXPECT_NEAR(rpy.x(), 12.0, 1e-9);
  EXPECT_NEAR(rpy.y(), -20.0, 1e-9);
  EXPECT_NEAR(rpy.z(), 31.0, 1e-9);
}

TEST(HandEyeSolverTest, RecoversSyntheticMount)
{
  const auto intrinsics = makeIntrinsics();
  const auto observations = makeObservations(intrinsics, 0.12);
  ASSERT_EQ(observations.size(), 20u);

  ghc::HandEyeSolver solver;
  const ghc::Coverage coverage = solver.evaluateCoverage(observations);
  EXPECT_TRUE(coverage.ready);
  EXPECT_GE(coverage.yaw_span_deg, 30.0);
  EXPECT_GE(coverage.pitch_span_deg, 14.0);

  const ghc::CalibrationResult result =
    solver.solve(observations, intrinsics, context());
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_TRUE(result.quality_ok) << result.message;
  EXPECT_LT(result.rms_px, 0.3);
  EXPECT_EQ(result.inlier_views, 20);

  const ghc::Pose true_optical = truePitchCameraOptical();
  const ghc::Pose true_link = truePitchCameraLink();
  const double translation_error =
    (result.T_pitch_camera_optical.translation() - true_optical.translation()).norm();
  const double rotation_error =
    rotationErrorDeg(result.T_pitch_camera_optical.linear(), true_optical.linear());
  EXPECT_LT(translation_error, 0.003);
  EXPECT_LT(rotation_error, 0.2);

  const double link_translation_error =
    (result.T_pitch_camera_link.translation() - true_link.translation()).norm();
  const double link_rotation_error =
    rotationErrorDeg(result.T_pitch_camera_link.linear(), true_link.linear());
  EXPECT_LT(link_translation_error, 0.003);
  EXPECT_LT(link_rotation_error, 0.2);
}

TEST(HandEyeSolverTest, CoverageNeedsBothAxes)
{
  ghc::HandEyeSolver solver;
  std::vector<ghc::Observation> observations(12);
  for (size_t i = 0; i < observations.size(); ++i) {
    observations[i].yaw = static_cast<double>(i) * 2.0 * kDegToRad;
    observations[i].pitch = 0.0;
  }
  const ghc::Coverage coverage = solver.evaluateCoverage(observations);
  EXPECT_FALSE(coverage.ready);
  EXPECT_GT(coverage.yaw_span_deg, 20.0);
  EXPECT_LT(coverage.pitch_span_deg, 15.0);
  ASSERT_FALSE(coverage.issues.empty());
}


TEST(HandEyeSolverTest, CoverageToleratesFloat32AngleQuantization)
{
  // GimbalFeed fields are float32.  A pitch sweep of exactly 15 degrees can
  // land a few 1e-7 degrees below the threshold after conversion to radians.
  ghc::HandEyeSolver solver;
  std::vector<ghc::Observation> observations;
  const double yaw_values[] = {-18.0, 0.0, 18.0};
  const double pitch_values[] = {-8.0, 7.0};
  for (const double yaw_deg : yaw_values) {
    for (const double pitch_deg : pitch_values) {
      for (int repeat = 0; repeat < 2; ++repeat) {
        ghc::Observation observation;
        observation.yaw = static_cast<double>(
          static_cast<float>(yaw_deg * kDegToRad));
        observation.pitch = static_cast<double>(
          static_cast<float>(pitch_deg * kDegToRad));
        observations.push_back(observation);
      }
    }
  }
  const ghc::Coverage coverage = solver.evaluateCoverage(observations);
  EXPECT_TRUE(coverage.ready);
  EXPECT_NEAR(coverage.pitch_span_deg, 15.0, 1e-7);
}

TEST(HandEyeSolverTest, RejectsTooFewSamples)
{
  const auto intrinsics = makeIntrinsics();
  const auto observations = makeObservations(intrinsics, 0.0);
  std::vector<ghc::Observation> few(observations.begin(), observations.begin() + 3);
  ghc::HandEyeSolver solver;
  const ghc::CalibrationResult result = solver.solve(few, intrinsics, context());
  EXPECT_FALSE(result.success);
  EXPECT_FALSE(result.message.empty());
}

TEST(AprilGridTargetTest, UsesBottomLeftRowMajorIds)
{
  ghc::CalibrationContext grid = aprilGridContext();
  grid.board_columns = 2;
  grid.board_rows = 2;
  grid.marker_size_m = 0.1;
  grid.board_separation_m = 0.1 * 0.3;

  std::string error;
  ASSERT_TRUE(ghc::validateTargetContext(grid, &error)) << error;
  const std::vector<int> ids = ghc::targetMarkerIds(grid);
  ASSERT_EQ(ids.size(), 4u);
  EXPECT_EQ(ids[0], 0);
  EXPECT_EQ(ids[3], 3);

  std::vector<cv::Point3f> points;
  ASSERT_TRUE(ghc::targetMarkerObjectPoints(grid, 0, &points));
  // ID 0 is the bottom-left tag: its top-left corner is (0, tagSize).
  EXPECT_NEAR(points[0].x, 0.0, 1e-6);
  EXPECT_NEAR(points[0].y, 0.1, 1e-6);
  EXPECT_NEAR(points[2].y, 0.0, 1e-6);

  // ID 2 is the top-left tag (row 1 from the bottom).
  ASSERT_TRUE(ghc::targetMarkerObjectPoints(grid, 2, &points));
  EXPECT_NEAR(points[0].y, 0.13 + 0.1, 1e-6);
}

TEST(AprilGridTargetTest, RecoversSyntheticMountFromAprilGrid)
{
  const auto intrinsics = makeIntrinsics();
  const auto grid = aprilGridContext();
  // 9 x 5 tags, tagSize=0.035 m, tagSpacing=0.3 => 45 tags, 180 corners/image.
  const auto observations = makeBoardObservations(intrinsics, grid, 0.12);
  ASSERT_EQ(observations.size(), 20u);
  ASSERT_EQ(observations.front().image_points.size(), 45u * 4u);

  ghc::HandEyeSolver solver;
  const ghc::Coverage coverage = solver.evaluateCoverage(observations);
  EXPECT_TRUE(coverage.ready);

  const ghc::CalibrationResult result =
    solver.solve(observations, intrinsics, grid);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_TRUE(result.quality_ok) << result.message;
  EXPECT_EQ(result.inlier_views, 20);
  EXPECT_EQ(result.total_corners, 20 * 180);

  const ghc::Pose true_optical = truePitchCameraOptical();
  const double translation_error =
    (result.T_pitch_camera_optical.translation() - true_optical.translation()).norm();
  const double rotation_error =
    rotationErrorDeg(result.T_pitch_camera_optical.linear(), true_optical.linear());
  EXPECT_LT(translation_error, 0.003);
  EXPECT_LT(rotation_error, 0.2);
}

TEST(BoardTargetTest, ResolvesIdsAndObjectPoints)
{
  ghc::CalibrationContext board_context = boardContext();
  board_context.board_rows = 2;
  board_context.board_columns = 3;
  board_context.board_first_marker_id = 5;
  std::string error;
  ASSERT_TRUE(ghc::validateTargetContext(board_context, &error)) << error;
  const std::vector<int> ids = ghc::targetMarkerIds(board_context);
  ASSERT_EQ(ids.size(), 6u);
  EXPECT_EQ(ids.front(), 5);
  EXPECT_EQ(ids.back(), 10);

  std::vector<cv::Point3f> points;
  ASSERT_TRUE(ghc::targetMarkerObjectPoints(board_context, 5, &points));
  ASSERT_EQ(points.size(), 4u);
  // OpenCV GridBoard convention: top-left marker, top-left corner is
  // (0, markerLength + separation), and y grows up.
  EXPECT_NEAR(points[0].x, 0.0, 1e-6);
  EXPECT_NEAR(points[0].y, 0.12 + 0.02 + 0.12, 1e-6);
  EXPECT_NEAR(points[1].x, 0.12, 1e-6);
  EXPECT_NEAR(points[2].y, 0.12 + 0.02, 1e-6);

  // Explicit row-major ID order (top row first) must override the sequential
  // first_marker_id ordering.
  ghc::CalibrationContext custom = board_context;
  custom.board_marker_ids = {3, 4, 5, 0, 1, 2};
  ASSERT_TRUE(ghc::validateTargetContext(custom, &error)) << error;
  ASSERT_TRUE(ghc::targetMarkerObjectPoints(custom, 3, &points));
  EXPECT_NEAR(points[0].y, 0.12 + 0.02 + 0.12, 1e-6);
  ASSERT_TRUE(ghc::targetMarkerObjectPoints(custom, 0, &points));
  EXPECT_NEAR(points[0].y, 0.12, 1e-6);
}

TEST(BoardTargetTest, RecoversSyntheticMountFromBoard)
{
  const auto intrinsics = makeIntrinsics();
  const auto board_context = boardContext();
  const auto observations = makeBoardObservations(intrinsics, board_context, 0.12);
  ASSERT_EQ(observations.size(), 20u);
  ASSERT_EQ(observations.front().image_points.size(), 36u);

  ghc::HandEyeSolver solver;
  const ghc::Coverage coverage = solver.evaluateCoverage(observations);
  EXPECT_TRUE(coverage.ready);

  const ghc::CalibrationResult result =
    solver.solve(observations, intrinsics, board_context);
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_TRUE(result.quality_ok) << result.message;
  EXPECT_EQ(result.inlier_views, 20);
  EXPECT_EQ(result.total_corners, 20 * 36);

  const ghc::Pose true_optical = truePitchCameraOptical();
  const double translation_error =
    (result.T_pitch_camera_optical.translation() - true_optical.translation()).norm();
  const double rotation_error =
    rotationErrorDeg(result.T_pitch_camera_optical.linear(), true_optical.linear());
  EXPECT_LT(translation_error, 0.003);
  EXPECT_LT(rotation_error, 0.2);
}

TEST(TagPoseTest, RecoversPoseAndReprojection)
{
  const auto intrinsics = makeIntrinsics();
  const ghc::Pose expected =
    ghc::poseFromRpyDeg(7.0, -9.0, 3.0, Eigen::Vector3d(0.02, -0.03, 0.8));
  std::vector<cv::Point2f> image_points;
  ASSERT_TRUE(project(expected, ghc::makeMarkerObjectPoints(0.12), intrinsics, &image_points));

  ghc::Pose actual;
  double error = 0.0;
  ASSERT_TRUE(ghc::solveTagPose(image_points, 0.12, intrinsics, &actual, &error));
  EXPECT_LT(error, 1e-4);
  EXPECT_LT((actual.translation() - expected.translation()).norm(), 1e-5);
  EXPECT_LT(rotationErrorDeg(actual.linear(), expected.linear()), 1e-3);
}
