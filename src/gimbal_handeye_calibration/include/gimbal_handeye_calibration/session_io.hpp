#pragma once

#include <string>
#include <vector>

#include "gimbal_handeye_calibration/handeye_solver.hpp"

namespace gimbal_handeye_calibration
{

struct SessionData
{
  int format_version = 1;
  CameraIntrinsics intrinsics;
  CalibrationContext context;
  std::vector<Observation> samples;
};

// Session files are YAML and contain the raw 2D tag corners, so a session can
// be re-solved offline without the camera or the gimbal.
bool saveSessionFile(const std::string & path, const SessionData & session, std::string * error);

bool loadSessionFile(const std::string & path, SessionData * session, std::string * error);

// Writes result.yaml and the URDF snippet.  Both files are replaced atomically.
bool saveResultFiles(const std::string & result_yaml_path,
                     const std::string & urdf_snippet_path,
                     const CalibrationResult & result,
                     const CalibrationContext & context,
                     std::string * error);

}  // namespace gimbal_handeye_calibration
