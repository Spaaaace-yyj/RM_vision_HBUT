#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <string>

#include "gimbal_handeye_calibration/handeye_solver.hpp"
#include "gimbal_handeye_calibration/session_io.hpp"

namespace ghc = gimbal_handeye_calibration;

namespace
{
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

void printUsage(const char * program)
{
  std::cout << "Usage: " << program << " <session.yaml> [--output <result_dir>]\n"
            << "\n"
            << "Re-solves a recorded hand-eye session offline.  The tag corners,\n"
            << "gimbal joint angles and camera intrinsics are read from the session.\n"
            << "If --output is omitted, result.yaml and urdf_camera_joint.txt are\n"
            << "written next to the session file.\n";
}

void printPose(const std::string & label, const ghc::Pose & pose)
{
  const Eigen::Vector3d rpy_deg = ghc::poseRpyDeg(pose);
  std::cout << label << "\n"
            << "  translation (m):   [" << pose.translation().x() << ", "
            << pose.translation().y() << ", " << pose.translation().z() << "]\n"
            << "  rpy (deg):         [" << rpy_deg.x() << ", " << rpy_deg.y() << ", "
            << rpy_deg.z() << "]\n";
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    printUsage(argv[0]);
    return 2;
  }
  std::string session_path = argv[1];
  std::string output_dir;
  for (int i = 2; i < argc; ++i) {
    const std::string argument = argv[i];
    if (argument == "--output" && i + 1 < argc) {
      output_dir = argv[++i];
    } else if (argument == "--help" || argument == "-h") {
      printUsage(argv[0]);
      return 0;
    } else {
      std::cerr << "Unknown argument: " << argument << "\n";
      printUsage(argv[0]);
      return 2;
    }
  }

  ghc::SessionData session;
  std::string error;
  if (!ghc::loadSessionFile(session_path, &session, &error)) {
    std::cerr << "Failed to load session: " << error << "\n";
    return 1;
  }
  if (session.samples.size() < 4) {
    std::cerr << "Session has only " << session.samples.size()
              << " samples; at least 4 are required.\n";
    return 1;
  }

  if (output_dir.empty()) {
    const std::filesystem::path parent = std::filesystem::path(session_path).parent_path();
    output_dir = parent.empty() ? "." : parent.string();
  }
  std::error_code ec;
  std::filesystem::create_directories(output_dir, ec);
  if (ec) {
    std::cerr << "Cannot create output directory '" << output_dir << "': "
              << ec.message() << "\n";
    return 1;
  }

  ghc::HandEyeSolver solver;
  if (ghc::isAprilGridTarget(session.context)) {
    std::cout << "Target: aprilgrid " << session.context.board_columns << " cols x "
              << session.context.board_rows << " rows, tagSize "
              << session.context.marker_size_m << " m, tagSpacing "
              << (session.context.board_separation_m / session.context.marker_size_m)
              << " (edge gap " << session.context.board_separation_m << " m), IDs [";
    const std::vector<int> ids = ghc::targetMarkerIds(session.context);
    for (size_t i = 0; i < ids.size(); ++i) {
      std::cout << (i == 0 ? "" : " ") << ids[i];
    }
    std::cout << "]\n";
  } else if (ghc::isBoardTarget(session.context)) {
    std::cout << "Target: board " << session.context.board_rows << " x "
              << session.context.board_columns << ", marker size "
              << session.context.marker_size_m << " m, gap "
              << session.context.board_separation_m << " m, IDs [";
    const std::vector<int> ids = ghc::targetMarkerIds(session.context);
    for (size_t i = 0; i < ids.size(); ++i) {
      std::cout << (i == 0 ? "" : " ") << ids[i];
    }
    std::cout << "]\n";
  } else {
    std::cout << "Target: single AprilTag " << session.context.marker_id
              << ", marker size " << session.context.marker_size_m << " m\n";
  }
  const ghc::Coverage coverage = solver.evaluateCoverage(session.samples);
  std::cout << "Samples: " << session.samples.size()
            << "  yaw span: " << coverage.yaw_span_deg << " deg"
            << "  pitch span: " << coverage.pitch_span_deg << " deg"
            << "  grid cells: " << coverage.grid_cells
            << "  spread ratio: " << coverage.spread_ratio << "\n";
  if (coverage.ready) {
    std::cout << "Coverage: READY\n";
  } else {
    std::cout << "Coverage: NOT READY\n";
    for (const auto & issue : coverage.issues) {
      std::cout << "  - " << issue << "\n";
    }
  }

  const ghc::CalibrationResult result =
    solver.solve(session.samples, session.intrinsics, session.context);
  if (!result.success) {
    std::cerr << "Calibration failed: " << result.message << "\n";
    return 1;
  }

  std::cout << std::fixed << std::setprecision(5);
  std::cout << "Calibration success: " << (result.success ? "yes" : "no") << "\n"
            << "Quality checks:      " << (result.quality_ok ? "PASS" : "FAIL") << "\n"
            << "Message:             " << result.message << "\n"
            << "Reprojection RMS:    " << result.rms_px << " px\n"
            << "Reprojection max:    " << result.max_px << " px\n"
            << "Inlier views:        " << result.inlier_views << "/"
            << result.sample_count << "\n"
            << "Condition number:    " << result.condition_number << "\n";
  printPose("T_pitch_camera_optical (camera optical frame in pitch frame):",
    result.T_pitch_camera_optical);
  printPose("T_pitch_camera_link (URDF camera_joint):", result.T_pitch_camera_link);
  printPose("T_base_target (fixed target board/tag in base frame):", result.T_base_target);

  const Eigen::Vector3d rpy_rad = ghc::poseRpyDeg(result.T_pitch_camera_link) * kDegToRad;
  std::cout << "URDF <origin xyz=\""
            << result.T_pitch_camera_link.translation().x() << ' '
            << result.T_pitch_camera_link.translation().y() << ' '
            << result.T_pitch_camera_link.translation().z() << "\" rpy=\""
            << rpy_rad.x() << ' ' << rpy_rad.y() << ' ' << rpy_rad.z() << "\" />\n";

  const std::string result_path =
    (std::filesystem::path(output_dir) / "result.yaml").string();
  const std::string urdf_path =
    (std::filesystem::path(output_dir) / "urdf_camera_joint.txt").string();
  if (!ghc::saveResultFiles(result_path, urdf_path, result, session.context, &error)) {
    std::cerr << "Failed to save result: " << error << "\n";
    return 1;
  }
  std::cout << "Saved: " << std::filesystem::absolute(result_path).string() << "\n"
            << "Saved: " << std::filesystem::absolute(urdf_path).string() << "\n";
  return result.quality_ok ? 0 : 3;
}
