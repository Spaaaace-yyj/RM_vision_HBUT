#include "gimbal_handeye_calibration/session_io.hpp"

#include <yaml-cpp/yaml.h>

#include <Eigen/Geometry>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

namespace gimbal_handeye_calibration
{
namespace
{
void emitDoubleVector(YAML::Emitter & out, const std::vector<double> & values)
{
  out << YAML::Flow << YAML::BeginSeq;
  for (const double value : values) {
    out << value;
  }
  out << YAML::EndSeq << YAML::Block;
}

std::vector<double> poseTranslation(const Pose & pose)
{
  return {
    pose.translation().x(), pose.translation().y(), pose.translation().z()
  };
}

std::vector<double> poseRotationMatrix(const Pose & pose)
{
  std::vector<double> values;
  values.reserve(9);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      values.push_back(pose.linear()(r, c));
    }
  }
  return values;
}

std::vector<double> poseQuaternion(const Pose & pose)
{
  Eigen::Quaterniond q(pose.linear());
  q.normalize();
  return {q.x(), q.y(), q.z(), q.w()};
}

std::vector<double> poseRpyDegVector(const Pose & pose)
{
  const Eigen::Vector3d rpy = poseRpyDeg(pose);
  return {rpy.x(), rpy.y(), rpy.z()};
}

void emitPose(YAML::Emitter & out, const Pose & pose)
{
  out << YAML::BeginMap;
  out << YAML::Key << "translation_m" << YAML::Value;
  emitDoubleVector(out, poseTranslation(pose));
  out << YAML::Key << "rotation_matrix" << YAML::Value;
  emitDoubleVector(out, poseRotationMatrix(pose));
  out << YAML::Key << "quaternion_xyzw" << YAML::Value;
  emitDoubleVector(out, poseQuaternion(pose));
  out << YAML::Key << "rpy_deg" << YAML::Value;
  emitDoubleVector(out, poseRpyDegVector(pose));
  out << YAML::EndMap;
}

bool ensureParentDirectory(const std::string & path, std::string * error)
{
  const std::filesystem::path file_path(path);
  const std::filesystem::path parent = file_path.parent_path();
  if (parent.empty()) {
    return true;
  }
  std::error_code ec;
  std::filesystem::create_directories(parent, ec);
  if (ec) {
    if (error != nullptr) {
      *error = "Cannot create directory " + parent.string() + ": " + ec.message();
    }
    return false;
  }
  return true;
}

bool writeTextAtomically(const std::string & path, const std::string & content, std::string * error)
{
  if (!ensureParentDirectory(path, error)) {
    return false;
  }
  const std::string temporary_path = path + ".tmp";
  {
    std::ofstream stream(temporary_path, std::ios::binary | std::ios::trunc);
    if (!stream) {
      if (error != nullptr) {
        *error = "Cannot open " + temporary_path + " for writing";
      }
      return false;
    }
    stream << content;
    if (!stream.good()) {
      if (error != nullptr) {
        *error = "Failed while writing " + temporary_path;
      }
      return false;
    }
  }
  std::error_code ec;
  std::filesystem::rename(temporary_path, path, ec);
  if (ec) {
    if (error != nullptr) {
      *error = "Cannot replace " + path + ": " + ec.message();
    }
    return false;
  }
  return true;
}

bool readDoubleVector(const YAML::Node & node, std::vector<double> * values)
{
  if (!node || !node.IsSequence()) {
    return false;
  }
  values->clear();
  values->reserve(node.size());
  for (const auto & item : node) {
    if (!item.IsScalar()) {
      return false;
    }
    try {
      const double value = item.as<double>();
      if (!std::isfinite(value)) {
        return false;
      }
      values->push_back(value);
    } catch (const YAML::Exception &) {
      return false;
    }
  }
  return true;
}

bool readIntVector(const YAML::Node & node, std::vector<int> * values)
{
  if (!node || !node.IsSequence()) {
    return false;
  }
  values->clear();
  values->reserve(node.size());
  for (const auto & item : node) {
    if (!item.IsScalar()) {
      return false;
    }
    try {
      values->push_back(item.as<int>());
    } catch (const YAML::Exception &) {
      return false;
    }
  }
  return true;
}

double requiredDouble(const YAML::Node & node, const std::string & key)
{
  if (!node[key] || !node[key].IsScalar()) {
    throw std::runtime_error("Missing numeric field: " + key);
  }
  const double value = node[key].as<double>();
  if (!std::isfinite(value)) {
    throw std::runtime_error("Non-finite numeric field: " + key);
  }
  return value;
}

std::string requiredString(const YAML::Node & node, const std::string & key)
{
  if (!node[key] || !node[key].IsScalar()) {
    throw std::runtime_error("Missing string field: " + key);
  }
  return node[key].as<std::string>();
}

bool loadContext(const YAML::Node & node,
                 int format_version,
                 CalibrationContext * context,
                 std::string * error)
{
  try {
    context->base_frame = requiredString(node, "base_frame");
    context->pitch_frame = requiredString(node, "pitch_frame");
    context->camera_link_frame = requiredString(node, "camera_link_frame");
    context->camera_optical_frame = requiredString(node, "camera_optical_frame");
    context->dictionary = requiredString(node, "dictionary");
    context->marker_id = node["marker_id"] ? node["marker_id"].as<int>() : 0;
    context->marker_size_m = requiredDouble(node, "marker_size_m");
    context->yaw_sign = requiredDouble(node, "yaw_sign");
    context->pitch_sign = requiredDouble(node, "pitch_sign");
    context->yaw_offset_deg = requiredDouble(node, "yaw_offset_deg");
    context->pitch_offset_deg = requiredDouble(node, "pitch_offset_deg");
    if (!readDoubleVector(node["camera_link_to_optical_rpy_deg"],
      &context->camera_link_to_optical_rpy_deg) ||
      context->camera_link_to_optical_rpy_deg.size() != 3)
    {
      throw std::runtime_error("camera_link_to_optical_rpy_deg must contain 3 values");
    }

    // format v1 only had the single-tag fields.  Treat it as single-target.
    if (node["target_type"]) {
      context->target_type = node["target_type"].as<std::string>();
    } else {
      context->target_type = "single";
    }
    if (format_version >= 2 && context->target_type == "board") {
      context->board_rows = node["board_rows"].as<int>();
      context->board_columns = node["board_columns"].as<int>();
      context->board_separation_m = requiredDouble(node, "board_separation_m");
      context->board_first_marker_id = node["board_first_marker_id"] ?
        node["board_first_marker_id"].as<int>() : 0;
      context->board_marker_ids.clear();
      if (node["board_marker_ids"]) {
        if (!readIntVector(node["board_marker_ids"], &context->board_marker_ids)) {
          throw std::runtime_error("board_marker_ids must be an integer sequence");
        }
      }
    } else if (format_version >= 2 && context->target_type == "aprilgrid") {
      // AprilGrid parameters are the Kalibr-style user-facing values.  Derive
      // the generic grid fields from tagCols/tagRows/tagSize/tagSpacing.
      const int tag_columns = node["tagCols"].as<int>();
      const int tag_rows = node["tagRows"].as<int>();
      const double tag_size = requiredDouble(node, "tagSize");
      const double tag_spacing = requiredDouble(node, "tagSpacing");
      context->board_columns = tag_columns;
      context->board_rows = tag_rows;
      context->marker_size_m = tag_size;
      context->board_separation_m = tag_size * tag_spacing;
      context->board_first_marker_id = node["board_first_marker_id"] ?
        node["board_first_marker_id"].as<int>() : 0;
      context->board_marker_ids.clear();
      if (node["board_marker_ids"]) {
        if (!readIntVector(node["board_marker_ids"], &context->board_marker_ids)) {
          throw std::runtime_error("board_marker_ids must be an integer sequence");
        }
      }
      context->marker_id = 0;
    } else if (format_version >= 2 && context->target_type == "single") {
      context->board_marker_ids.clear();
    }
  } catch (const std::exception & e) {
    if (error != nullptr) {
      *error = std::string("Invalid context: ") + e.what();
    }
    return false;
  }

  std::string target_error;
  if (!validateTargetContext(*context, &target_error)) {
    if (error != nullptr) {
      *error = "Invalid context: " + target_error;
    }
    return false;
  }
  if (std::abs(context->yaw_sign) < 1e-9 || std::abs(context->pitch_sign) < 1e-9) {
    if (error != nullptr) {
      *error = "yaw_sign and pitch_sign must be non-zero";
    }
    return false;
  }
  return true;
}

bool loadCamera(const YAML::Node & node, CameraIntrinsics * intrinsics, std::string * error)
{
  try {
    intrinsics->width = node["width"].as<int>();
    intrinsics->height = node["height"].as<int>();
    std::vector<double> k;
    std::vector<double> d;
    if (!readDoubleVector(node["camera_matrix"], &k) || k.size() != 9) {
      throw std::runtime_error("camera_matrix must contain 9 values");
    }
    if (node["distortion_coefficients"]) {
      if (!readDoubleVector(node["distortion_coefficients"], &d)) {
        throw std::runtime_error("distortion_coefficients is not a numeric sequence");
      }
    }
    intrinsics->camera_matrix = cv::Mat(3, 3, CV_64F);
    for (int i = 0; i < 9; ++i) {
      intrinsics->camera_matrix.at<double>(i / 3, i % 3) = k[i];
    }
    if (d.empty()) {
      intrinsics->distortion_coefficients = cv::Mat::zeros(1, 5, CV_64F);
    } else {
      intrinsics->distortion_coefficients = cv::Mat(1, static_cast<int>(d.size()), CV_64F);
      for (size_t i = 0; i < d.size(); ++i) {
        intrinsics->distortion_coefficients.at<double>(0, static_cast<int>(i)) = d[i];
      }
    }
  } catch (const std::exception & e) {
    if (error != nullptr) {
      *error = std::string("Invalid camera intrinsics: ") + e.what();
    }
    return false;
  }
  if (!intrinsics->valid()) {
    if (error != nullptr) {
      *error = "Camera intrinsics are not valid";
    }
    return false;
  }
  return true;
}

bool loadSamples(const YAML::Node & node,
                 const CalibrationContext & context,
                 int format_version,
                 std::vector<Observation> * samples,
                 std::string * error)
{
  (void)format_version;
  if (!node || !node.IsSequence()) {
    if (error != nullptr) {
      *error = "samples must be a sequence";
    }
    return false;
  }
  samples->clear();
  samples->reserve(node.size());
  size_t index = 0;
  for (const auto & item : node) {
    try {
      Observation observation;
      observation.stamp = requiredDouble(item, "stamp");
      observation.yaw = requiredDouble(item, "yaw");
      observation.pitch = requiredDouble(item, "pitch");
      observation.yaw_feed = requiredDouble(item, "yaw_feed");
      observation.pitch_feed = requiredDouble(item, "pitch_feed");
      observation.pnp_reprojection_error_px =
        requiredDouble(item, "pnp_reprojection_error_px");

      const YAML::Node points = item["image_points"];
      if (!points || !points.IsSequence() || points.size() < 4 ||
        points.size() % 4 != 0)
      {
        throw std::runtime_error(
                "image_points must contain at least 4 corners in groups of 4");
      }
      for (const auto & point_node : points) {
        std::vector<double> values;
        if (!readDoubleVector(point_node, &values) || values.size() != 2) {
          throw std::runtime_error("each image point must be [x, y]");
        }
        observation.image_points.emplace_back(
          static_cast<float>(values[0]), static_cast<float>(values[1]));
      }
      if (context.target_type == "single" && observation.image_points.size() != 4) {
        throw std::runtime_error("single-tag observations must have exactly 4 corners");
      }

      const YAML::Node object_point_nodes = item["object_points"];
      if (object_point_nodes && object_point_nodes.IsSequence()) {
        if (object_point_nodes.size() != points.size()) {
          throw std::runtime_error("object_points count must match image_points count");
        }
        for (const auto & point_node : object_point_nodes) {
          std::vector<double> values;
          if (!readDoubleVector(point_node, &values) || values.size() != 3) {
            throw std::runtime_error("each object point must be [x, y, z]");
          }
          observation.object_points.emplace_back(
            static_cast<float>(values[0]), static_cast<float>(values[1]),
            static_cast<float>(values[2]));
        }
      } else if (context.target_type == "single" &&
        observation.image_points.size() == 4)
      {
        // Format v1 (or a hand-written single-tag session) did not store 3D
        // points.  Reconstruct them from the known marker size.
        observation.object_points = makeMarkerObjectPoints(context.marker_size_m);
      } else {
        throw std::runtime_error("object_points missing for a multi-marker observation");
      }

      const YAML::Node marker_id_nodes = item["marker_ids"];
      if (marker_id_nodes && marker_id_nodes.IsSequence()) {
        if (!readIntVector(marker_id_nodes, &observation.marker_ids)) {
          throw std::runtime_error("marker_ids must be an integer sequence");
        }
        if (observation.marker_ids.size() != observation.image_points.size() / 4) {
          throw std::runtime_error("marker_ids count must match markers (corners / 4)");
        }
      } else if (context.target_type == "single") {
        observation.marker_ids.push_back(context.marker_id);
      }

      samples->push_back(std::move(observation));
    } catch (const std::exception & e) {
      if (error != nullptr) {
        *error = "Invalid sample " + std::to_string(index) + ": " + e.what();
      }
      return false;
    }
    ++index;
  }
  return true;
}

bool emitSession(const SessionData & session, std::string * yaml_text, std::string * error)
{
  YAML::Emitter out;
  out.SetDoublePrecision(12);
  out << YAML::BeginMap;
  out << YAML::Key << "format_version" << YAML::Value << session.format_version;

  out << YAML::Key << "context" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "base_frame" << YAML::Value << session.context.base_frame;
  out << YAML::Key << "pitch_frame" << YAML::Value << session.context.pitch_frame;
  out << YAML::Key << "camera_link_frame" << YAML::Value << session.context.camera_link_frame;
  out << YAML::Key << "camera_optical_frame" << YAML::Value <<
    session.context.camera_optical_frame;
  out << YAML::Key << "dictionary" << YAML::Value << session.context.dictionary;
  out << YAML::Key << "target_type" << YAML::Value << session.context.target_type;
  out << YAML::Key << "marker_id" << YAML::Value << session.context.marker_id;
  out << YAML::Key << "marker_size_m" << YAML::Value << session.context.marker_size_m;
  out << YAML::Key << "board_rows" << YAML::Value << session.context.board_rows;
  out << YAML::Key << "board_columns" << YAML::Value << session.context.board_columns;
  out << YAML::Key << "board_separation_m" << YAML::Value <<
    session.context.board_separation_m;
  out << YAML::Key << "board_first_marker_id" << YAML::Value <<
    session.context.board_first_marker_id;
  out << YAML::Key << "board_marker_ids" << YAML::Value << YAML::BeginSeq;
  for (const int id : session.context.board_marker_ids) {
    out << id;
  }
  out << YAML::EndSeq;
  if (isAprilGridTarget(session.context)) {
    out << YAML::Key << "tagCols" << YAML::Value << session.context.board_columns;
    out << YAML::Key << "tagRows" << YAML::Value << session.context.board_rows;
    out << YAML::Key << "tagSize" << YAML::Value << session.context.marker_size_m;
    out << YAML::Key << "tagSpacing" << YAML::Value <<
      (session.context.board_separation_m / session.context.marker_size_m);
  }
  out << YAML::Key << "yaw_sign" << YAML::Value << session.context.yaw_sign;
  out << YAML::Key << "pitch_sign" << YAML::Value << session.context.pitch_sign;
  out << YAML::Key << "yaw_offset_deg" << YAML::Value << session.context.yaw_offset_deg;
  out << YAML::Key << "pitch_offset_deg" << YAML::Value << session.context.pitch_offset_deg;
  out << YAML::Key << "camera_link_to_optical_rpy_deg" << YAML::Value;
  emitDoubleVector(out, session.context.camera_link_to_optical_rpy_deg);
  out << YAML::EndMap;

  out << YAML::Key << "camera" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "width" << YAML::Value << session.intrinsics.width;
  out << YAML::Key << "height" << YAML::Value << session.intrinsics.height;
  std::vector<double> k;
  if (!session.intrinsics.camera_matrix.empty() &&
    session.intrinsics.camera_matrix.rows == 3 &&
    session.intrinsics.camera_matrix.cols == 3)
  {
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        k.push_back(session.intrinsics.camera_matrix.at<double>(r, c));
      }
    }
  }
  std::vector<double> d;
  if (!session.intrinsics.distortion_coefficients.empty()) {
    cv::Mat matrix = session.intrinsics.distortion_coefficients;
    if (!matrix.isContinuous()) {
      matrix = matrix.clone();
    }
    for (size_t i = 0; i < static_cast<size_t>(matrix.total()); ++i) {
      d.push_back(matrix.ptr<double>(0)[i]);
    }
  }
  out << YAML::Key << "camera_matrix" << YAML::Value;
  emitDoubleVector(out, k);
  out << YAML::Key << "distortion_coefficients" << YAML::Value;
  emitDoubleVector(out, d);
  out << YAML::EndMap;

  out << YAML::Key << "samples" << YAML::Value << YAML::BeginSeq;
  for (const auto & observation : session.samples) {
    out << YAML::BeginMap;
    out << YAML::Key << "stamp" << YAML::Value << observation.stamp;
    out << YAML::Key << "yaw" << YAML::Value << observation.yaw;
    out << YAML::Key << "pitch" << YAML::Value << observation.pitch;
    out << YAML::Key << "yaw_feed" << YAML::Value << observation.yaw_feed;
    out << YAML::Key << "pitch_feed" << YAML::Value << observation.pitch_feed;
    out << YAML::Key << "pnp_reprojection_error_px" << YAML::Value <<
      observation.pnp_reprojection_error_px;
    out << YAML::Key << "image_points" << YAML::Value << YAML::BeginSeq;
    for (const auto & point : observation.image_points) {
      out << YAML::Flow << YAML::BeginSeq << point.x << point.y << YAML::EndSeq <<
        YAML::Block;
    }
    out << YAML::EndSeq;
    out << YAML::Key << "object_points" << YAML::Value << YAML::BeginSeq;
    for (const auto & point : observation.object_points) {
      out << YAML::Flow << YAML::BeginSeq << point.x << point.y << point.z <<
        YAML::EndSeq << YAML::Block;
    }
    out << YAML::EndSeq;
    out << YAML::Key << "marker_ids" << YAML::Value << YAML::BeginSeq;
    for (const int id : observation.marker_ids) {
      out << id;
    }
    out << YAML::EndSeq;
    out << YAML::EndMap;
  }
  out << YAML::EndSeq;
  out << YAML::EndMap;

  if (!out.good()) {
    if (error != nullptr) {
      *error = out.GetLastError();
    }
    return false;
  }
  *yaml_text = out.c_str();
  return true;
}

bool emitResult(const CalibrationResult & result,
                const CalibrationContext & context,
                std::string * yaml_text,
                std::string * error)
{
  YAML::Emitter out;
  out.SetDoublePrecision(12);
  out << YAML::BeginMap;
  out << YAML::Key << "calibration" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "generated_by" << YAML::Value << "gimbal_handeye_calibration";
  out << YAML::Key << "success" << YAML::Value << result.success;
  out << YAML::Key << "quality_ok" << YAML::Value << result.quality_ok;
  out << YAML::Key << "message" << YAML::Value << result.message;

  out << YAML::Key << "target" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "type" << YAML::Value << context.target_type;
  out << YAML::Key << "dictionary" << YAML::Value << context.dictionary;
  if (isAprilGridTarget(context)) {
    out << YAML::Key << "tagCols" << YAML::Value << context.board_columns;
    out << YAML::Key << "tagRows" << YAML::Value << context.board_rows;
    out << YAML::Key << "tagSize" << YAML::Value << context.marker_size_m;
    out << YAML::Key << "tagSpacing" << YAML::Value <<
      (context.board_separation_m / context.marker_size_m);
    if (!context.board_marker_ids.empty()) {
      out << YAML::Key << "board_marker_ids" << YAML::Value << YAML::BeginSeq;
      for (const int id : context.board_marker_ids) {
        out << id;
      }
      out << YAML::EndSeq;
    } else if (context.board_first_marker_id != 0) {
      out << YAML::Key << "board_first_marker_id" << YAML::Value <<
        context.board_first_marker_id;
    }
  } else if (isBoardTarget(context)) {
    out << YAML::Key << "marker_size_m" << YAML::Value << context.marker_size_m;
    out << YAML::Key << "board_rows" << YAML::Value << context.board_rows;
    out << YAML::Key << "board_columns" << YAML::Value << context.board_columns;
    out << YAML::Key << "board_separation_m" << YAML::Value <<
      context.board_separation_m;
    out << YAML::Key << "board_first_marker_id" << YAML::Value <<
      context.board_first_marker_id;
    out << YAML::Key << "board_marker_ids" << YAML::Value << YAML::BeginSeq;
    for (const int id : targetMarkerIds(context)) {
      out << id;
    }
    out << YAML::EndSeq;
  } else {
    out << YAML::Key << "marker_id" << YAML::Value << context.marker_id;
    out << YAML::Key << "marker_size_m" << YAML::Value << context.marker_size_m;
  }
  out << YAML::EndMap;

  out << YAML::Key << "frames" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "base" << YAML::Value << context.base_frame;
  out << YAML::Key << "pitch" << YAML::Value << context.pitch_frame;
  out << YAML::Key << "camera_link" << YAML::Value << context.camera_link_frame;
  out << YAML::Key << "camera_optical" << YAML::Value << context.camera_optical_frame;
  out << YAML::EndMap;

  // The two transforms below are the main deliverables:
  //   T_pitch_camera_optical : used directly with PnP / optical camera frame.
  //   T_pitch_camera_link    : convert to the URDF camera_joint origin.
  out << YAML::Key << "T_pitch_camera_optical" << YAML::Value;
  emitPose(out, result.T_pitch_camera_optical);
  out << YAML::Key << "T_pitch_camera_link" << YAML::Value;
  emitPose(out, result.T_pitch_camera_link);
  out << YAML::Key << "T_base_target" << YAML::Value;
  emitPose(out, result.T_base_target);

  out << YAML::Key << "urdf_camera_joint" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "origin_xyz_m" << YAML::Value;
  emitDoubleVector(out, poseTranslation(result.T_pitch_camera_link));
  const Eigen::Vector3d rpy_deg = poseRpyDeg(result.T_pitch_camera_link);
  out << YAML::Key << "origin_rpy_deg" << YAML::Value;
  emitDoubleVector(out, {rpy_deg.x(), rpy_deg.y(), rpy_deg.z()});
  out << YAML::Key << "origin_rpy_rad" << YAML::Value;
  emitDoubleVector(out, {
    rpy_deg.x() * 3.14159265358979323846 / 180.0,
    rpy_deg.y() * 3.14159265358979323846 / 180.0,
    rpy_deg.z() * 3.14159265358979323846 / 180.0});
  out << YAML::EndMap;

  out << YAML::Key << "statistics" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "samples" << YAML::Value << result.sample_count;
  out << YAML::Key << "rms_px" << YAML::Value << result.rms_px;
  out << YAML::Key << "max_px" << YAML::Value << result.max_px;
  out << YAML::Key << "inlier_views" << YAML::Value << result.inlier_views;
  out << YAML::Key << "inlier_corners" << YAML::Value << result.inlier_corners;
  out << YAML::Key << "total_corners" << YAML::Value << result.total_corners;
  out << YAML::Key << "condition_number" << YAML::Value << result.condition_number;
  out << YAML::Key << "x_rotation_std_deg" << YAML::Value;
  emitDoubleVector(out, {
    result.x_rotation_std_deg.x(), result.x_rotation_std_deg.y(),
    result.x_rotation_std_deg.z()});
  out << YAML::Key << "x_translation_std_m" << YAML::Value;
  emitDoubleVector(out, {
    result.x_translation_std_m.x(), result.x_translation_std_m.y(),
    result.x_translation_std_m.z()});
  out << YAML::Key << "per_view_rms_px" << YAML::Value;
  emitDoubleVector(out, result.per_view_rms_px);
  out << YAML::Key << "per_view_max_px" << YAML::Value;
  emitDoubleVector(out, result.per_view_max_px);
  out << YAML::EndMap;

  out << YAML::Key << "coverage" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "ready" << YAML::Value << result.coverage.ready;
  out << YAML::Key << "samples" << YAML::Value << result.coverage.sample_count;
  out << YAML::Key << "yaw_span_deg" << YAML::Value << result.coverage.yaw_span_deg;
  out << YAML::Key << "pitch_span_deg" << YAML::Value << result.coverage.pitch_span_deg;
  out << YAML::Key << "grid_cells" << YAML::Value << result.coverage.grid_cells;
  out << YAML::Key << "spread_ratio" << YAML::Value << result.coverage.spread_ratio;
  out << YAML::Key << "issues" << YAML::Value << YAML::BeginSeq;
  for (const auto & issue : result.coverage.issues) {
    out << issue;
  }
  out << YAML::EndSeq;
  out << YAML::EndMap;

  out << YAML::Key << "settings" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "yaw_sign" << YAML::Value << context.yaw_sign;
  out << YAML::Key << "pitch_sign" << YAML::Value << context.pitch_sign;
  out << YAML::Key << "yaw_offset_deg" << YAML::Value << context.yaw_offset_deg;
  out << YAML::Key << "pitch_offset_deg" << YAML::Value << context.pitch_offset_deg;
  out << YAML::Key << "camera_link_to_optical_rpy_deg" << YAML::Value;
  emitDoubleVector(out, context.camera_link_to_optical_rpy_deg);
  out << YAML::EndMap;

  out << YAML::EndMap;
  out << YAML::EndMap;

  if (!out.good()) {
    if (error != nullptr) {
      *error = out.GetLastError();
    }
    return false;
  }
  *yaml_text = out.c_str();
  return true;
}

bool emitUrdfSnippet(const CalibrationResult & result,
                     const CalibrationContext & context,
                     std::string * text)
{
  const Eigen::Vector3d xyz = result.T_pitch_camera_link.translation();
  const Eigen::Vector3d rpy = poseRpyDeg(result.T_pitch_camera_link);
  std::ostringstream stream;
  stream << std::fixed << std::setprecision(9);
  stream << "# Generated by gimbal_handeye_calibration.  Replace the camera_joint\n"
         << "# origin in the URDF/xacro with the values below.\n"
         << "# xyz is in meters, rpy is in radians (fixed-axis roll, pitch, yaw).\n"
         << "# Parent: " << context.pitch_frame << ", child: " << context.camera_link_frame
         << "\n\n";
  stream << "<origin xyz=\"" << xyz.x() << ' ' << xyz.y() << ' ' << xyz.z()
         << "\" rpy=\"" << rpy.x() << ' ' << rpy.y() << ' ' << rpy.z() << "\" />\n\n";
  stream << "# Equivalent xacro arguments (replace the existing defaults):\n"
         << "<xacro:arg name=\"xyz\" default=\"" << xyz.x() << ' ' << xyz.y() << ' ' <<
    xyz.z() << "\" />\n"
         << "<xacro:arg name=\"rpy\" default=\"" << rpy.x() << ' ' << rpy.y() << ' ' <<
    rpy.z() << "\" />\n";
  *text = stream.str();
  return true;
}

}  // namespace

bool saveSessionFile(const std::string & path, const SessionData & session, std::string * error)
{
  if (path.empty()) {
    if (error != nullptr) {
      *error = "Session path is empty";
    }
    return false;
  }
  std::string yaml_text;
  if (!emitSession(session, &yaml_text, error)) {
    return false;
  }
  return writeTextAtomically(path, yaml_text, error);
}

bool loadSessionFile(const std::string & path, SessionData * session, std::string * error)
{
  if (session == nullptr) {
    if (error != nullptr) {
      *error = "Session output pointer is null";
    }
    return false;
  }
  if (path.empty()) {
    if (error != nullptr) {
      *error = "Session path is empty";
    }
    return false;
  }
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception & e) {
    if (error != nullptr) {
      *error = std::string("Cannot read session: ") + e.what();
    }
    return false;
  }
  if (!root || !root.IsMap()) {
    if (error != nullptr) {
      *error = "Session file is not a YAML map";
    }
    return false;
  }

  SessionData loaded;
  try {
    if (!root["format_version"] || !root["format_version"].IsScalar()) {
      throw std::runtime_error("Missing format_version");
    }
    loaded.format_version = root["format_version"].as<int>();
    if (loaded.format_version != 1 && loaded.format_version != 2) {
      throw std::runtime_error(
        "Unsupported session format_version " + std::to_string(loaded.format_version));
    }
    if (!loadContext(root["context"], loaded.format_version, &loaded.context, error)) {
      return false;
    }
    if (!loadCamera(root["camera"], &loaded.intrinsics, error)) {
      return false;
    }
    if (!loadSamples(
        root["samples"], loaded.context, loaded.format_version, &loaded.samples, error))
    {
      return false;
    }
  } catch (const std::exception & e) {
    if (error != nullptr) {
      *error = std::string("Invalid session: ") + e.what();
    }
    return false;
  }
  *session = std::move(loaded);
  return true;
}

bool saveResultFiles(const std::string & result_yaml_path,
                     const std::string & urdf_snippet_path,
                     const CalibrationResult & result,
                     const CalibrationContext & context,
                     std::string * error)
{
  if (result_yaml_path.empty() || urdf_snippet_path.empty()) {
    if (error != nullptr) {
      *error = "Result paths are empty";
    }
    return false;
  }
  std::string yaml_text;
  if (!emitResult(result, context, &yaml_text, error)) {
    return false;
  }
  if (!writeTextAtomically(result_yaml_path, yaml_text, error)) {
    return false;
  }
  std::string snippet;
  if (!emitUrdfSnippet(result, context, &snippet)) {
    if (error != nullptr) {
      *error = "Cannot generate URDF snippet";
    }
    return false;
  }
  return writeTextAtomically(urdf_snippet_path, snippet, error);
}

}  // namespace gimbal_handeye_calibration
