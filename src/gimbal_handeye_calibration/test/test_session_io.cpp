#include <gtest/gtest.h>

#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include "gimbal_handeye_calibration/handeye_solver.hpp"
#include "gimbal_handeye_calibration/session_io.hpp"

namespace ghc = gimbal_handeye_calibration;

namespace
{
ghc::CameraIntrinsics makeIntrinsics()
{
  ghc::CameraIntrinsics intrinsics;
  intrinsics.width = 640;
  intrinsics.height = 480;
  intrinsics.camera_matrix = (cv::Mat_<double>(3, 3) <<
    600.0, 0.0, 320.0,
    0.0, 601.0, 240.0,
    0.0, 0.0, 1.0);
  intrinsics.distortion_coefficients =
    (cv::Mat_<double>(1, 5) << -0.01, 0.02, 0.001, -0.002, 0.0);
  return intrinsics;
}

std::string readFile(const std::filesystem::path & path)
{
  std::ifstream stream(path);
  std::ostringstream content;
  content << stream.rdbuf();
  return content.str();
}

}  // namespace

TEST(SessionIoTest, RoundTripsSession)
{
  const std::filesystem::path directory =
    std::filesystem::temp_directory_path() /
    ("gimbal_handeye_session_test_" + std::to_string(getpid()));
  std::filesystem::create_directories(directory);
  const std::filesystem::path path = directory / "session.yaml";

  ghc::SessionData session;
  session.format_version = 2;
  session.intrinsics = makeIntrinsics();
  session.context.target_type = "single";
  session.context.marker_size_m = 0.08;
  session.context.marker_id = 7;
  session.context.dictionary = "DICT_APRILTAG_36h11";
  session.context.yaw_sign = -1.0;
  session.context.pitch_sign = -1.0;
  session.context.yaw_offset_deg = 0.25;
  session.context.base_frame = "odom";
  session.context.camera_link_to_optical_rpy_deg = {-90.0, 0.0, -90.0};

  ghc::Observation first;
  first.stamp = 12.5;
  first.yaw = 0.1;
  first.pitch = -0.2;
  first.yaw_feed = -0.1;
  first.pitch_feed = 0.2;
  first.pnp_reprojection_error_px = 0.34;
  first.image_points = {
    cv::Point2f(10.5f, 20.25f), cv::Point2f(110.5f, 21.0f),
    cv::Point2f(111.0f, 121.5f), cv::Point2f(9.0f, 120.0f)};
  first.object_points = ghc::makeMarkerObjectPoints(0.08);
  first.marker_ids = {7};
  session.samples.push_back(first);
  session.samples.push_back(first);
  session.samples.back().stamp = 13.5;

  std::string error;
  ASSERT_TRUE(ghc::saveSessionFile(path.string(), session, &error)) << error;
  EXPECT_TRUE(std::filesystem::exists(path));

  ghc::SessionData loaded;
  ASSERT_TRUE(ghc::loadSessionFile(path.string(), &loaded, &error)) << error;
  EXPECT_EQ(loaded.format_version, 2);
  EXPECT_EQ(loaded.samples.size(), 2u);
  EXPECT_NEAR(loaded.context.marker_size_m, 0.08, 1e-12);
  EXPECT_EQ(loaded.context.marker_id, 7);
  EXPECT_NEAR(loaded.context.yaw_offset_deg, 0.25, 1e-12);
  EXPECT_NEAR(loaded.intrinsics.camera_matrix.at<double>(0, 0), 600.0, 1e-12);
  EXPECT_NEAR(loaded.intrinsics.camera_matrix.at<double>(1, 1), 601.0, 1e-12);
  ASSERT_EQ(loaded.intrinsics.distortion_coefficients.total(), 5u);
  EXPECT_NEAR(loaded.intrinsics.distortion_coefficients.at<double>(0, 1), 0.02, 1e-12);
  ASSERT_EQ(loaded.samples[0].image_points.size(), 4u);
  EXPECT_NEAR(loaded.samples[0].stamp, 12.5, 1e-12);
  EXPECT_NEAR(loaded.samples[0].yaw, 0.1, 1e-12);
  EXPECT_NEAR(loaded.samples[0].pitch, -0.2, 1e-12);
  EXPECT_NEAR(loaded.samples[0].image_points[2].x, 111.0, 1e-9);
  EXPECT_NEAR(loaded.samples[0].image_points[2].y, 121.5, 1e-9);
  ASSERT_EQ(loaded.samples[0].object_points.size(), 4u);
  EXPECT_NEAR(loaded.samples[0].object_points[1].x, 0.04, 1e-9);
  ASSERT_EQ(loaded.samples[0].marker_ids.size(), 1u);
  EXPECT_EQ(loaded.samples[0].marker_ids[0], 7);

  std::filesystem::remove_all(directory);
}

TEST(SessionIoTest, RoundTripsBoardSession)
{
  const std::filesystem::path directory =
    std::filesystem::temp_directory_path() /
    ("gimbal_handeye_board_session_test_" + std::to_string(getpid()));
  std::filesystem::create_directories(directory);
  const std::filesystem::path path = directory / "board_session.yaml";

  ghc::SessionData session;
  session.format_version = 2;
  session.intrinsics = makeIntrinsics();
  session.context.target_type = "board";
  session.context.marker_size_m = 0.10;
  session.context.board_rows = 2;
  session.context.board_columns = 3;
  session.context.board_separation_m = 0.02;
  session.context.board_first_marker_id = 5;
  session.context.dictionary = "DICT_APRILTAG_36h11";

  ghc::Observation observation;
  observation.stamp = 1.0;
  observation.yaw = 0.2;
  observation.pitch = -0.1;
  observation.yaw_feed = -0.2;
  observation.pitch_feed = 0.1;
  observation.pnp_reprojection_error_px = 0.25;
  for (const int id : {5, 7}) {
    std::vector<cv::Point3f> object_points;
    ASSERT_TRUE(ghc::targetMarkerObjectPoints(session.context, id, &object_points));
    observation.marker_ids.push_back(id);
    for (const auto & point : object_points) {
      observation.object_points.push_back(point);
      observation.image_points.push_back(cv::Point2f(100.0f, 200.0f));
    }
  }
  session.samples.push_back(observation);

  std::string error;
  ASSERT_TRUE(ghc::saveSessionFile(path.string(), session, &error)) << error;
  ghc::SessionData loaded;
  ASSERT_TRUE(ghc::loadSessionFile(path.string(), &loaded, &error)) << error;

  EXPECT_EQ(loaded.format_version, 2);
  EXPECT_EQ(loaded.context.target_type, "board");
  EXPECT_EQ(loaded.context.board_rows, 2);
  EXPECT_EQ(loaded.context.board_columns, 3);
  EXPECT_NEAR(loaded.context.board_separation_m, 0.02, 1e-12);
  EXPECT_EQ(loaded.context.board_first_marker_id, 5);
  const std::vector<int> ids = ghc::targetMarkerIds(loaded.context);
  ASSERT_EQ(ids.size(), 6u);
  EXPECT_EQ(ids.front(), 5);
  EXPECT_EQ(ids.back(), 10);
  ASSERT_EQ(loaded.samples.size(), 1u);
  ASSERT_EQ(loaded.samples[0].image_points.size(), 8u);
  ASSERT_EQ(loaded.samples[0].object_points.size(), 8u);
  ASSERT_EQ(loaded.samples[0].marker_ids.size(), 2u);
  EXPECT_EQ(loaded.samples[0].marker_ids[0], 5);
  EXPECT_EQ(loaded.samples[0].marker_ids[1], 7);

  std::filesystem::remove_all(directory);
}

TEST(SessionIoTest, RoundTripsAprilGridSession)
{
  const std::filesystem::path directory =
    std::filesystem::temp_directory_path() /
    ("gimbal_handeye_aprilgrid_session_test_" + std::to_string(getpid()));
  std::filesystem::create_directories(directory);
  const std::filesystem::path path = directory / "aprilgrid_session.yaml";

  ghc::SessionData session;
  session.format_version = 2;
  session.intrinsics = makeIntrinsics();
  session.context.target_type = "aprilgrid";
  session.context.marker_size_m = 0.035;
  session.context.board_columns = 9;
  session.context.board_rows = 5;
  session.context.board_separation_m = 0.035 * 0.3;

  ghc::Observation observation;
  observation.stamp = 1.0;
  observation.yaw_feed = -0.1;
  observation.pitch_feed = 0.2;
  std::vector<cv::Point3f> object_points;
  ASSERT_TRUE(ghc::targetMarkerObjectPoints(session.context, 0, &object_points));
  observation.marker_ids = {0};
  for (const auto & point : object_points) {
    observation.object_points.push_back(point);
    observation.image_points.push_back(cv::Point2f(100.0f, 200.0f));
  }
  session.samples.push_back(observation);

  std::string error;
  ASSERT_TRUE(ghc::saveSessionFile(path.string(), session, &error)) << error;
  ghc::SessionData loaded;
  ASSERT_TRUE(ghc::loadSessionFile(path.string(), &loaded, &error)) << error;
  EXPECT_EQ(loaded.context.target_type, "aprilgrid");
  EXPECT_EQ(loaded.context.board_columns, 9);
  EXPECT_EQ(loaded.context.board_rows, 5);
  EXPECT_NEAR(loaded.context.marker_size_m, 0.035, 1e-12);
  EXPECT_NEAR(loaded.context.board_separation_m, 0.0105, 1e-12);
  ASSERT_EQ(loaded.samples.size(), 1u);
  ASSERT_EQ(loaded.samples[0].object_points.size(), 4u);

  std::ifstream stream(path);
  std::ostringstream text;
  text << stream.rdbuf();
  const std::string yaml = text.str();
  EXPECT_NE(yaml.find("tagCols: 9"), std::string::npos);
  EXPECT_NE(yaml.find("tagRows: 5"), std::string::npos);
  EXPECT_NE(yaml.find("tagSize: 0.035"), std::string::npos);
  EXPECT_NE(yaml.find("tagSpacing: 0.3"), std::string::npos);

  std::filesystem::remove_all(directory);
}

TEST(SessionIoTest, LoadsLegacyV1SingleTagSession)
{
  const std::filesystem::path directory =
    std::filesystem::temp_directory_path() /
    ("gimbal_handeye_v1_session_test_" + std::to_string(getpid()));
  std::filesystem::create_directories(directory);
  const std::filesystem::path path = directory / "v1_session.yaml";
  {
    std::ofstream stream(path);
    stream << R"YAML(format_version: 1
context:
  base_frame: odom
  pitch_frame: pitch_link
  camera_link_frame: camera_link
  camera_optical_frame: camera_optical_frame
  dictionary: DICT_APRILTAG_36h11
  marker_id: 0
  marker_size_m: 0.08
  yaw_sign: -1
  pitch_sign: -1
  yaw_offset_deg: 0
  pitch_offset_deg: 0
  camera_link_to_optical_rpy_deg: [-90, 0, -90]
camera:
  width: 640
  height: 480
  camera_matrix: [600, 0, 320, 0, 600, 240, 0, 0, 1]
  distortion_coefficients: [0, 0, 0, 0, 0]
samples:
  - stamp: 1.0
    yaw: 0.1
    pitch: -0.2
    yaw_feed: -0.1
    pitch_feed: 0.2
    pnp_reprojection_error_px: 0.2
    image_points:
      - [10, 20]
      - [110, 20]
      - [110, 120]
      - [10, 120]
)YAML";
  }

  std::string error;
  ghc::SessionData loaded;
  ASSERT_TRUE(ghc::loadSessionFile(path.string(), &loaded, &error)) << error;
  EXPECT_EQ(loaded.format_version, 1);
  EXPECT_EQ(loaded.context.target_type, "single");
  EXPECT_EQ(loaded.context.marker_id, 0);
  ASSERT_EQ(loaded.samples.size(), 1u);
  ASSERT_EQ(loaded.samples[0].image_points.size(), 4u);
  ASSERT_EQ(loaded.samples[0].object_points.size(), 4u);
  const auto expected = ghc::makeMarkerObjectPoints(0.08);
  EXPECT_NEAR(loaded.samples[0].object_points[0].x, expected[0].x, 1e-9);
  EXPECT_NEAR(loaded.samples[0].object_points[2].y, expected[2].y, 1e-9);
  ASSERT_EQ(loaded.samples[0].marker_ids.size(), 1u);
  EXPECT_EQ(loaded.samples[0].marker_ids[0], 0);

  std::filesystem::remove_all(directory);
}

TEST(SessionIoTest, WritesResultAndUrdfSnippet)
{
  const std::filesystem::path directory =
    std::filesystem::temp_directory_path() /
    ("gimbal_handeye_result_test_" + std::to_string(getpid()));
  std::filesystem::create_directories(directory);
  const std::filesystem::path result_path = directory / "result.yaml";
  const std::filesystem::path urdf_path = directory / "urdf_camera_joint.txt";

  ghc::CalibrationContext context;
  context.marker_size_m = 0.1;
  ghc::CalibrationResult result;
  result.success = true;
  result.quality_ok = true;
  result.message = "ok";
  result.T_pitch_camera_optical = ghc::poseFromRpyDeg(
    -90.0, 0.0, -9.0, Eigen::Vector3d(0.05, -0.02, 0.1));
  result.T_pitch_camera_link = ghc::poseFromRpyDeg(
    2.0, 3.0, -4.0, Eigen::Vector3d(0.05, -0.02, 0.1));
  result.T_base_target = ghc::poseFromRpyDeg(
    10.0, -5.0, 8.0, Eigen::Vector3d(0.8, 0.1, 0.2));
  result.sample_count = 12;
  result.rms_px = 0.25;
  result.max_px = 0.7;
  result.inlier_views = 12;
  result.inlier_corners = 48;
  result.total_corners = 48;
  result.condition_number = 42.0;
  result.coverage.ready = true;
  result.coverage.sample_count = 12;

  std::string error;
  ASSERT_TRUE(
    ghc::saveResultFiles(
      result_path.string(), urdf_path.string(), result, context, &error)) << error;

  const std::string yaml = readFile(result_path);
  EXPECT_NE(yaml.find("T_pitch_camera_optical"), std::string::npos);
  EXPECT_NE(yaml.find("T_pitch_camera_link"), std::string::npos);
  EXPECT_NE(yaml.find("T_base_target"), std::string::npos);
  EXPECT_NE(yaml.find("target:"), std::string::npos);
  EXPECT_NE(yaml.find("quality_ok: true"), std::string::npos);
  EXPECT_NE(yaml.find("origin_xyz_m"), std::string::npos);

  const std::string urdf = readFile(urdf_path);
  EXPECT_NE(urdf.find("<origin xyz=\""), std::string::npos);
  EXPECT_NE(urdf.find("camera_joint"), std::string::npos);

  std::filesystem::remove_all(directory);
}
