#include "gimbal_handeye_calibration/handeye_solver.hpp"

#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>

#include <Eigen/Eigenvalues>
#include <Eigen/LU>

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <sstream>
#include <utility>

namespace gimbal_handeye_calibration
{
namespace
{
constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

struct State
{
  Pose X = Pose::Identity();  // T_pitch_camera_optical
  Pose M = Pose::Identity();  // T_base_target
};

Eigen::Matrix3d expSO3(const Eigen::Vector3d & rotation_vector)
{
  const double theta = rotation_vector.norm();
  if (theta < 1e-12) {
    const Eigen::Matrix3d skew =
      (Eigen::Matrix3d() << 0.0, -rotation_vector.z(), rotation_vector.y(),
      rotation_vector.z(), 0.0, -rotation_vector.x(),
      -rotation_vector.y(), rotation_vector.x(), 0.0).finished();
    return Eigen::Matrix3d::Identity() + skew;
  }
  return Eigen::AngleAxisd(theta, rotation_vector / theta).toRotationMatrix();
}

// Local perturbation: T <- T * [Exp(dr), dt].
void applyLocalDelta(Pose & pose, const Eigen::Vector3d & dr, const Eigen::Vector3d & dt)
{
  const Eigen::Matrix3d old_rotation = pose.linear();
  pose.linear() = old_rotation * expSO3(dr);
  pose.translation() += old_rotation * dt;
}

void applyStateDelta(State & state, const Eigen::Matrix<double, 12, 1> & delta)
{
  applyLocalDelta(state.X, delta.head<3>(), delta.segment<3>(3));
  applyLocalDelta(state.M, delta.segment<3>(6), delta.tail<3>());
}

void stateFromDelta(const State & state, const Eigen::Matrix<double, 12, 1> & delta, State * out)
{
  *out = state;
  applyStateDelta(*out, delta);
}

bool toCvPose(const Pose & pose, cv::Mat * rvec, cv::Mat * tvec)
{
  cv::Mat rotation(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      rotation.at<double>(r, c) = pose.linear()(r, c);
    }
  }
  cv::Rodrigues(rotation, *rvec);
  *tvec = cv::Mat(3, 1, CV_64F);
  tvec->at<double>(0) = pose.translation().x();
  tvec->at<double>(1) = pose.translation().y();
  tvec->at<double>(2) = pose.translation().z();
  return rvec->rows == 3 && tvec->rows == 3;
}

bool projectObjectPoints(const Pose & T_cam_tag,
                         const std::vector<cv::Point3f> & object_points,
                         const CameraIntrinsics & intrinsics,
                         std::vector<cv::Point2f> * projected)
{
  if (!intrinsics.valid()) {
    return false;
  }

  // Reject points behind the camera instead of letting perspective division
  // produce large, misleading reprojection errors during optimization.
  for (const auto & point : object_points) {
    const Eigen::Vector3d p = T_cam_tag * Eigen::Vector3d(point.x, point.y, point.z);
    if (p.z() <= 1e-4) {
      return false;
    }
  }

  cv::Mat rvec;
  cv::Mat tvec;
  toCvPose(T_cam_tag, &rvec, &tvec);
  const cv::Mat distortion =
    intrinsics.distortion_coefficients.empty() ?
    cv::Mat::zeros(1, 5, CV_64F) : intrinsics.distortion_coefficients;

  try {
    cv::projectPoints(object_points, rvec, tvec, intrinsics.camera_matrix, distortion, *projected);
  } catch (const cv::Exception &) {
    return false;
  }

  if (projected->size() != object_points.size()) {
    return false;
  }
  for (const auto & p : *projected) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
      return false;
    }
  }
  return true;
}

double reprojectionRms(const std::vector<cv::Point2f> & projected,
                       const std::vector<cv::Point2f> & observed)
{
  double sum_sq = 0.0;
  const size_t n = std::min(projected.size(), observed.size());
  for (size_t i = 0; i < n; ++i) {
    sum_sq += (projected[i].x - observed[i].x) * (projected[i].x - observed[i].x) +
      (projected[i].y - observed[i].y) * (projected[i].y - observed[i].y);
  }
  return n == 0 ? 0.0 : std::sqrt(sum_sq / static_cast<double>(n));
}

double huberWeight(double error, double delta)
{
  if (delta <= 0.0 || error <= delta) {
    return 1.0;
  }
  return delta / error;
}

double huberCost(double error, double delta)
{
  if (delta <= 0.0 || error <= delta) {
    return error * error;
  }
  return 2.0 * delta * error - delta * delta;
}

bool poseFromRvecTvec(const cv::Mat & rvec, const cv::Mat & tvec, Pose * pose)
{
  if (rvec.empty() || tvec.empty()) {
    return false;
  }
  cv::Mat rotation;
  cv::Rodrigues(rvec, rotation);
  if (rotation.rows != 3 || rotation.cols != 3 || tvec.total() != 3) {
    return false;
  }
  if (!cv::checkRange(rotation) || !cv::checkRange(tvec)) {
    return false;
  }
  const double det = cv::determinant(rotation);
  if (!std::isfinite(det) || det < 0.9) {
    return false;
  }
  pose->setIdentity();
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      pose->linear()(r, c) = rotation.at<double>(r, c);
    }
  }
  pose->translation() = Eigen::Vector3d(
    tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
  return true;
}

Pose averagePoses(const std::vector<Pose> & poses)
{
  if (poses.empty()) {
    return Pose::Identity();
  }
  Eigen::Vector3d translation = Eigen::Vector3d::Zero();
  for (const auto & pose : poses) {
    translation += pose.translation();
  }
  translation /= static_cast<double>(poses.size());

  Eigen::Quaterniond reference(poses.front().rotation());
  reference.normalize();
  Eigen::Quaterniond sum(0.0, 0.0, 0.0, 0.0);
  for (const auto & pose : poses) {
    Eigen::Quaterniond q(pose.rotation());
    q.normalize();
    if (q.dot(reference) < 0.0) {
      q.coeffs() *= -1.0;
    }
    sum.coeffs() += q.coeffs();
  }
  if (sum.norm() < 1e-9) {
    return poses.front();
  }
  sum.normalize();
  Pose result = Pose::Identity();
  result.linear() = sum.toRotationMatrix();
  result.translation() = translation;
  return result;
}

bool calibrateHandEyeInitial(const std::vector<Pose> & base_from_pitch,
                             const std::vector<Pose> & cam_from_tag,
                             Pose * T_pitch_camera,
                             std::string * error)
{
  std::vector<cv::Mat> R_gripper2base;
  std::vector<cv::Mat> t_gripper2base;
  std::vector<cv::Mat> R_target2cam;
  std::vector<cv::Mat> t_target2cam;
  const size_t n = std::min(base_from_pitch.size(), cam_from_tag.size());
  for (size_t i = 0; i < n; ++i) {
    cv::Mat R(3, 3, CV_64F);
    cv::Mat t(3, 1, CV_64F);
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        R.at<double>(r, c) = base_from_pitch[i].linear()(r, c);
        t.at<double>(r, 0) = base_from_pitch[i].translation()(r);
      }
    }
    R_gripper2base.push_back(R);
    t_gripper2base.push_back(t);

    cv::Mat R_b(3, 3, CV_64F);
    cv::Mat t_b(3, 1, CV_64F);
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        R_b.at<double>(r, c) = cam_from_tag[i].linear()(r, c);
        t_b.at<double>(r, 0) = cam_from_tag[i].translation()(r);
      }
    }
    R_target2cam.push_back(R_b);
    t_target2cam.push_back(t_b);
  }

  const std::vector<cv::HandEyeCalibrationMethod> methods = {
    cv::CALIB_HAND_EYE_DANIILIDIS,
    cv::CALIB_HAND_EYE_PARK,
    cv::CALIB_HAND_EYE_HORAUD,
    cv::CALIB_HAND_EYE_TSAI,
    cv::CALIB_HAND_EYE_ANDREFF
  };

  std::string last_error;
  for (const auto method : methods) {
    try {
      cv::Mat R_cam2gripper;
      cv::Mat t_cam2gripper;
      cv::calibrateHandEye(
        R_gripper2base, t_gripper2base, R_target2cam, t_target2cam,
        R_cam2gripper, t_cam2gripper, method);
      if (R_cam2gripper.rows != 3 || R_cam2gripper.cols != 3 ||
        t_cam2gripper.total() != 3 || !cv::checkRange(R_cam2gripper) ||
        !cv::checkRange(t_cam2gripper))
      {
        continue;
      }
      const double det = cv::determinant(R_cam2gripper);
      if (!std::isfinite(det) || det < 0.9) {
        continue;
      }
      Pose candidate = Pose::Identity();
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
          candidate.linear()(r, c) = R_cam2gripper.at<double>(r, c);
        }
        candidate.translation()(r) = t_cam2gripper.at<double>(r, 0);
      }

      // OpenCV's eye-in-hand solver returns T_pitch_camera_optical when the
      // gripper joint frames are fed in as T_pitch2base and PnP poses as
      // T_cam_target.  Verify it against a few relative motions before using it.
      bool plausible = true;
      for (size_t i = 0; i + 1 < n && plausible; ++i) {
        // G_i X B_i = T_base_tag  =>  (G_{i+1}^-1 G_i) X = X (B_{i+1} B_i^-1)
        const Pose A = base_from_pitch[i + 1].inverse() * base_from_pitch[i];
        const Pose B = cam_from_tag[i + 1] * cam_from_tag[i].inverse();
        const Pose lhs = A * candidate;
        const Pose rhs = candidate * B;
        const double t_diff = (lhs.translation() - rhs.translation()).norm();
        const double r_cos = std::clamp(
          (lhs.linear().transpose() * rhs.linear()).trace() * 0.5 - 0.5, -1.0, 1.0);
        const double angle = std::acos(r_cos) * kRadToDeg;
        // Allow generous slack for noisy observations but reject clearly
        // inconsistent (for example inverted) solutions.
        if (t_diff > 0.15 || angle > 8.0) {
          plausible = false;
        }
      }
      if (!plausible) {
        continue;
      }
      *T_pitch_camera = candidate;
      return true;
    } catch (const cv::Exception & e) {
      last_error = e.what();
    }
  }
  if (error != nullptr) {
    *error = "OpenCV calibrateHandEye failed for all methods";
    if (!last_error.empty()) {
      *error += ": " + last_error;
    }
  }
  return false;
}

bool residualsForState(const State & state,
                       const std::vector<Pose> & base_from_pitch,
                       const std::vector<Observation> & observations,
                       const CameraIntrinsics & intrinsics,
                       Eigen::VectorXd * residuals)
{
  size_t total_points = 0;
  for (const auto & observation : observations) {
    total_points += std::min(observation.image_points.size(), observation.object_points.size());
  }
  residuals->resize(static_cast<Eigen::Index>(total_points * 2));

  Eigen::Index row = 0;
  for (size_t i = 0; i < observations.size(); ++i) {
    const auto & observation = observations[i];
    const size_t point_count =
      std::min(observation.image_points.size(), observation.object_points.size());
    const Pose T_cam_target = (base_from_pitch[i] * state.X).inverse() * state.M;
    std::vector<cv::Point2f> projected;
    const bool ok = projectObjectPoints(
      T_cam_target, observation.object_points, intrinsics, &projected);
    for (size_t j = 0; j < point_count; ++j) {
      if (!ok || projected.size() != point_count) {
        (*residuals)[row] = 1e4;
        (*residuals)[row + 1] = 1e4;
      } else {
        (*residuals)[row] = projected[j].x - observation.image_points[j].x;
        (*residuals)[row + 1] = projected[j].y - observation.image_points[j].y;
      }
      row += 2;
    }
  }
  return true;
}

double robustCost(const Eigen::VectorXd & residuals, double huber_delta)
{
  double cost = 0.0;
  for (Eigen::Index i = 0; i + 1 < residuals.size(); i += 2) {
    const double e = std::hypot(residuals[i], residuals[i + 1]);
    cost += huberCost(e, huber_delta);
  }
  return cost;
}

void buildNormalEquations(const State & state,
                          const std::vector<Pose> & base_from_pitch,
                          const std::vector<Observation> & observations,
                          const CameraIntrinsics & intrinsics,
                          double huber_delta,
                          Eigen::Matrix<double, 12, 12> * H,
                          Eigen::Matrix<double, 12, 1> * g,
                          Eigen::MatrixXd * J_out,
                          Eigen::VectorXd * residual_out,
                          double * cost)
{
  Eigen::VectorXd residuals;
  residualsForState(state, base_from_pitch, observations, intrinsics, &residuals);

  const Eigen::Index m = residuals.size();
  Eigen::MatrixXd J(m, 12);
  const double h = 1e-6;
  for (int k = 0; k < 12; ++k) {
    Eigen::Matrix<double, 12, 1> delta = Eigen::Matrix<double, 12, 1>::Zero();
    delta[k] = h;
    State plus;
    State minus;
    stateFromDelta(state, delta, &plus);
    stateFromDelta(state, -delta, &minus);
    Eigen::VectorXd r_plus;
    Eigen::VectorXd r_minus;
    residualsForState(plus, base_from_pitch, observations, intrinsics, &r_plus);
    residualsForState(minus, base_from_pitch, observations, intrinsics, &r_minus);
    J.col(k) = (r_plus - r_minus) / (2.0 * h);
  }

  H->setZero();
  g->setZero();
  for (Eigen::Index corner = 0; corner * 2 + 1 < m; ++corner) {
    const Eigen::Index row = corner * 2;
    const double e = std::hypot(residuals[row], residuals[row + 1]);
    const double w = huberWeight(e, huber_delta);
    const Eigen::Vector2d r(residuals[row], residuals[row + 1]);
    const Eigen::Matrix<double, 2, 12> Jc = J.middleRows<2>(row);
    H->noalias() += w * (Jc.transpose() * Jc);
    g->noalias() += w * (Jc.transpose() * r);
  }

  if (cost != nullptr) {
    *cost = robustCost(residuals, huber_delta);
  }
  if (J_out != nullptr) {
    *J_out = J;
  }
  if (residual_out != nullptr) {
    *residual_out = residuals;
  }
}

bool solveLevenbergMarquardt(State * state,
                             const std::vector<Pose> & base_from_pitch,
                             const std::vector<Observation> & observations,
                             const CameraIntrinsics & intrinsics,
                             const SolverOptions & options)
{
  double lambda = 1e-4;
  double current_cost = 0.0;
  {
    Eigen::Matrix<double, 12, 12> H;
    Eigen::Matrix<double, 12, 1> g;
    buildNormalEquations(
      *state, base_from_pitch, observations, intrinsics,
      options.huber_delta_px, &H, &g, nullptr, nullptr, &current_cost);
  }

  for (int iteration = 0; iteration < options.max_iterations; ++iteration) {
    Eigen::Matrix<double, 12, 12> H;
    Eigen::Matrix<double, 12, 1> g;
    buildNormalEquations(
      *state, base_from_pitch, observations, intrinsics,
      options.huber_delta_px, &H, &g, nullptr, nullptr, &current_cost);

    bool accepted = false;
    Eigen::Matrix<double, 12, 1> accepted_step = Eigen::Matrix<double, 12, 1>::Zero();
    double accepted_cost = current_cost;

    for (int attempt = 0; attempt < 12; ++attempt) {
      Eigen::Matrix<double, 12, 12> damped = H;
      for (int k = 0; k < 12; ++k) {
        damped(k, k) += lambda * std::max(H(k, k), 1e-6);
      }
      Eigen::LDLT<Eigen::Matrix<double, 12, 12>> solver(damped);
      if (solver.info() != Eigen::Success) {
        lambda = std::min(lambda * 10.0, 1e10);
        continue;
      }
      const Eigen::Matrix<double, 12, 1> step = solver.solve(-g);
      if (!step.allFinite()) {
        lambda = std::min(lambda * 10.0, 1e10);
        continue;
      }
      if (step.norm() < 1e-12) {
        accepted = false;
        break;
      }

      Eigen::Matrix<double, 12, 1> limited = step;
      const double rot_norm = std::max(
        limited.head<3>().norm(), limited.segment<3>(6).norm());
      const double trans_norm = std::max(
        limited.segment<3>(3).norm(), limited.tail<3>().norm());
      const double limit = std::max(rot_norm / 0.5, trans_norm / 0.5);
      if (limit > 1.0) {
        limited /= limit;
      }

      State candidate;
      stateFromDelta(*state, limited, &candidate);
      Eigen::VectorXd residuals;
      residualsForState(candidate, base_from_pitch, observations, intrinsics, &residuals);
      const double candidate_cost = robustCost(residuals, options.huber_delta_px);
      if (std::isfinite(candidate_cost) && candidate_cost < current_cost) {
        *state = candidate;
        current_cost = candidate_cost;
        accepted = true;
        accepted_step = limited;
        accepted_cost = candidate_cost;
        lambda = std::max(lambda * 0.3, 1e-10);
        break;
      }
      lambda = std::min(lambda * 10.0, 1e10);
    }

    if (!accepted) {
      break;
    }
    if (accepted_step.norm() < 1e-10) {
      break;
    }
    if (current_cost <= 1e-16) {
      break;
    }
    if (current_cost - accepted_cost < 1e-12 * std::max(1.0, current_cost)) {
      break;
    }
  }
  return true;
}

std::string joinIssues(const std::vector<std::string> & issues)
{
  std::ostringstream stream;
  for (size_t i = 0; i < issues.size(); ++i) {
    if (i != 0) {
      stream << "; ";
    }
    stream << issues[i];
  }
  return stream.str();
}

}  // namespace

bool CameraIntrinsics::valid() const
{
  if (camera_matrix.rows != 3 || camera_matrix.cols != 3 || width <= 0 || height <= 0) {
    return false;
  }
  if (camera_matrix.type() != CV_64F || !cv::checkRange(camera_matrix)) {
    return false;
  }
  const double fx = camera_matrix.at<double>(0, 0);
  const double fy = camera_matrix.at<double>(1, 1);
  const double cx = camera_matrix.at<double>(0, 2);
  const double cy = camera_matrix.at<double>(1, 2);
  if (fx <= 1.0 || fy <= 1.0 || cx < 0.0 || cy < 0.0) {
    return false;
  }
  if (cx > static_cast<double>(width) * 2.0 || cy > static_cast<double>(height) * 2.0) {
    return false;
  }
  if (camera_matrix.at<double>(2, 2) < 1e-6) {
    return false;
  }
  if (!distortion_coefficients.empty()) {
    if (distortion_coefficients.type() != CV_64F ||
      !cv::checkRange(distortion_coefficients))
    {
      return false;
    }
  }
  return true;
}

double wrapToPi(double angle)
{
  double wrapped = std::atan2(std::sin(angle), std::cos(angle));
  if (wrapped >= kPi) {
    wrapped -= 2.0 * kPi;
  }
  return wrapped;
}

Pose poseFromRpyDeg(double roll_deg, double pitch_deg, double yaw_deg,
                    const Eigen::Vector3d & translation)
{
  const Eigen::AngleAxisd roll(roll_deg * kDegToRad, Eigen::Vector3d::UnitX());
  const Eigen::AngleAxisd pitch(pitch_deg * kDegToRad, Eigen::Vector3d::UnitY());
  const Eigen::AngleAxisd yaw(yaw_deg * kDegToRad, Eigen::Vector3d::UnitZ());
  Pose pose = Pose::Identity();
  pose.linear() = (yaw * pitch * roll).toRotationMatrix();
  pose.translation() = translation;
  return pose;
}

Eigen::Vector3d rotationToRpyDeg(const Eigen::Matrix3d & rotation)
{
  const double sin_pitch = std::clamp(-rotation(2, 0), -1.0, 1.0);
  const double pitch = std::asin(sin_pitch);
  double roll = 0.0;
  double yaw = 0.0;
  if (std::abs(std::cos(pitch)) > 1e-8) {
    roll = std::atan2(rotation(2, 1), rotation(2, 2));
    yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  } else {
    roll = std::atan2(-rotation(1, 2), rotation(1, 1));
    yaw = 0.0;
  }
  return Eigen::Vector3d(roll, pitch, yaw) * kRadToDeg;
}

Eigen::Vector3d poseRpyDeg(const Pose & pose)
{
  return rotationToRpyDeg(pose.linear());
}

Pose poseFromRzRy(double yaw, double pitch)
{
  Pose pose = Pose::Identity();
  pose.linear() =
    (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY())).toRotationMatrix();
  return pose;
}

std::vector<cv::Point3f> makeMarkerObjectPoints(double marker_size_m)
{
  const float half = static_cast<float>(marker_size_m * 0.5);
  return {
    cv::Point3f(-half, half, 0.0f),
    cv::Point3f(half, half, 0.0f),
    cv::Point3f(half, -half, 0.0f),
    cv::Point3f(-half, -half, 0.0f)
  };
}

bool isBoardTarget(const CalibrationContext & context)
{
  return context.target_type == "board";
}

bool isAprilGridTarget(const CalibrationContext & context)
{
  return context.target_type == "aprilgrid";
}

bool isGridTarget(const CalibrationContext & context)
{
  return isBoardTarget(context) || isAprilGridTarget(context);
}

bool validateTargetContext(const CalibrationContext & context, std::string * error)
{
  if (context.target_type != "single" && context.target_type != "board" &&
    context.target_type != "aprilgrid")
  {
    if (error != nullptr) {
      *error = "target_type must be 'single', 'board' or 'aprilgrid'";
    }
    return false;
  }
  if (!std::isfinite(context.marker_size_m) || context.marker_size_m <= 0.0) {
    if (error != nullptr) {
      *error = "marker_size_m must be positive";
    }
    return false;
  }
  if (!std::isfinite(context.board_separation_m) || context.board_separation_m < 0.0) {
    if (error != nullptr) {
      *error = "board_separation_m must be non-negative";
    }
    return false;
  }
  if (!isGridTarget(context)) {
    if (context.marker_id < 0) {
      if (error != nullptr) {
        *error = "marker_id must be non-negative";
      }
      return false;
    }
    return true;
  }

  if (context.board_rows <= 0 || context.board_columns <= 0) {
    if (error != nullptr) {
      *error = "board_rows and board_columns must be positive";
    }
    return false;
  }
  const size_t expected_count =
    static_cast<size_t>(context.board_rows) * static_cast<size_t>(context.board_columns);
  if (context.board_marker_ids.empty()) {
    if (context.board_first_marker_id < 0) {
      if (error != nullptr) {
        *error = "board_first_marker_id must be non-negative";
      }
      return false;
    }
    return true;
  }
  if (context.board_marker_ids.size() != expected_count) {
    if (error != nullptr) {
      *error = "board_marker_ids must contain board_rows * board_columns IDs";
    }
    return false;
  }
  std::set<int> seen;
  for (const int id : context.board_marker_ids) {
    if (id < 0) {
      if (error != nullptr) {
        *error = "board_marker_ids must be non-negative";
      }
      return false;
    }
    if (!seen.insert(id).second) {
      if (error != nullptr) {
        *error = "board_marker_ids contains duplicate IDs";
      }
      return false;
    }
  }
  return true;
}

std::vector<int> targetMarkerIds(const CalibrationContext & context)
{
  if (!isGridTarget(context)) {
    return {context.marker_id};
  }
  if (!context.board_marker_ids.empty()) {
    return context.board_marker_ids;
  }
  const int count = context.board_rows * context.board_columns;
  std::vector<int> ids;
  ids.reserve(static_cast<size_t>(count));
  for (int i = 0; i < count; ++i) {
    ids.push_back(context.board_first_marker_id + i);
  }
  return ids;
}

std::vector<cv::Point3f> makeBoardMarkerObjectPoints(int row,
                                                     int column,
                                                     int rows,
                                                     int columns,
                                                     double marker_size_m,
                                                     double separation_m)
{
  (void)columns;
  const float size = static_cast<float>(marker_size_m);
  const float step = static_cast<float>(marker_size_m + separation_m);
  const float x_left = static_cast<float>(column) * step;
  // Row 0 is the top row: the board origin is at the bottom-left outer corner.
  const float y_bottom = static_cast<float>(rows - 1 - row) * step;
  return {
    cv::Point3f(x_left, y_bottom + size, 0.0f),
    cv::Point3f(x_left + size, y_bottom + size, 0.0f),
    cv::Point3f(x_left + size, y_bottom, 0.0f),
    cv::Point3f(x_left, y_bottom, 0.0f)
  };
}

bool targetMarkerObjectPoints(const CalibrationContext & context,
                              int marker_id,
                              std::vector<cv::Point3f> * points)
{
  if (points == nullptr || !validateTargetContext(context, nullptr)) {
    return false;
  }
  if (!isGridTarget(context)) {
    if (marker_id != context.marker_id) {
      return false;
    }
    *points = makeMarkerObjectPoints(context.marker_size_m);
    return true;
  }

  const std::vector<int> ids = targetMarkerIds(context);
  const auto it = std::find(ids.begin(), ids.end(), marker_id);
  if (it == ids.end()) {
    return false;
  }
  const int index = static_cast<int>(std::distance(ids.begin(), it));
  const int column = index % context.board_columns;
  int row = index / context.board_columns;
  if (isAprilGridTarget(context)) {
    // Kalibr AprilGrid IDs are row-major from the bottom-left marker.  Convert
    // to the top-row index used by makeBoardMarkerObjectPoints.
    row = context.board_rows - 1 - row;
  }
  *points = makeBoardMarkerObjectPoints(
    row, column, context.board_rows, context.board_columns,
    context.marker_size_m, context.board_separation_m);
  return true;
}

bool solvePlanarTargetPose(const std::vector<cv::Point2f> & image_points,
                           const std::vector<cv::Point3f> & object_points,
                           const CameraIntrinsics & intrinsics,
                           bool square_marker,
                           Pose * T_cam_target,
                           double * reprojection_rms_px)
{
  if (T_cam_target == nullptr || image_points.size() < 4 ||
    image_points.size() != object_points.size() || !intrinsics.valid())
  {
    return false;
  }
  for (const auto & point : image_points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
      return false;
    }
  }
  for (const auto & point : object_points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      return false;
    }
  }

  const cv::Mat distortion =
    intrinsics.distortion_coefficients.empty() ?
    cv::Mat::zeros(1, 5, CV_64F) : intrinsics.distortion_coefficients;

  std::vector<cv::Mat> rvecs;
  std::vector<cv::Mat> tvecs;
  try {
    const cv::SolvePnPMethod method =
      (square_marker && image_points.size() == 4) ?
      cv::SOLVEPNP_IPPE_SQUARE : cv::SOLVEPNP_IPPE;
    const int count = cv::solvePnPGeneric(
      object_points, image_points, intrinsics.camera_matrix, distortion,
      rvecs, tvecs, false, method);
    if (count <= 0 || rvecs.empty() || tvecs.empty()) {
      return false;
    }
  } catch (const cv::Exception &) {
    return false;
  }

  int best_index = -1;
  double best_error = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < rvecs.size() && i < tvecs.size(); ++i) {
    Pose candidate;
    if (!poseFromRvecTvec(rvecs[i], tvecs[i], &candidate)) {
      continue;
    }
    std::vector<cv::Point2f> projected;
    if (!projectObjectPoints(candidate, object_points, intrinsics, &projected)) {
      continue;
    }
    const double error = reprojectionRms(projected, image_points);
    if (error < best_error) {
      best_error = error;
      best_index = static_cast<int>(i);
    }
  }
  if (best_index < 0) {
    return false;
  }

  cv::Mat rvec = rvecs[best_index].clone();
  cv::Mat tvec = tvecs[best_index].clone();
  try {
    cv::solvePnPRefineLM(
      object_points, image_points, intrinsics.camera_matrix, distortion, rvec, tvec);
  } catch (const cv::Exception &) {
    // Keep the IPPE solution if refinement is unavailable.
  }

  Pose refined;
  if (!poseFromRvecTvec(rvec, tvec, &refined)) {
    return false;
  }
  if (refined.translation().z() <= 1e-4) {
    return false;
  }
  std::vector<cv::Point2f> projected;
  if (!projectObjectPoints(refined, object_points, intrinsics, &projected)) {
    return false;
  }
  *T_cam_target = refined;
  if (reprojection_rms_px != nullptr) {
    *reprojection_rms_px = reprojectionRms(projected, image_points);
  }
  return true;
}

bool solveTagPose(const std::vector<cv::Point2f> & image_points,
                  double marker_size_m,
                  const CameraIntrinsics & intrinsics,
                  Pose * T_cam_tag,
                  double * reprojection_rms_px)
{
  if (image_points.size() != 4 || marker_size_m <= 0.0) {
    return false;
  }
  return solvePlanarTargetPose(
    image_points, makeMarkerObjectPoints(marker_size_m), intrinsics, true,
    T_cam_tag, reprojection_rms_px);
}

HandEyeSolver::HandEyeSolver(const SolverOptions & options)
: options_(options)
{
}

Coverage HandEyeSolver::evaluateCoverage(const std::vector<Observation> & observations) const
{
  Coverage coverage;
  coverage.sample_count = static_cast<int>(observations.size());
  if (observations.empty()) {
    coverage.issues.push_back("No samples collected");
    return coverage;
  }

  coverage.reference_yaw = observations.front().yaw;
  coverage.reference_pitch = observations.front().pitch;
  coverage.relative_yaw_deg.reserve(observations.size());
  coverage.relative_pitch_deg.reserve(observations.size());

  double yaw_span_rad = 0.0;
  double pitch_span_rad = 0.0;
  for (size_t i = 0; i < observations.size(); ++i) {
    const double relative_yaw = wrapToPi(observations[i].yaw - coverage.reference_yaw);
    const double relative_pitch = observations[i].pitch - coverage.reference_pitch;
    coverage.relative_yaw_deg.push_back(relative_yaw * kRadToDeg);
    coverage.relative_pitch_deg.push_back(relative_pitch * kRadToDeg);
    for (size_t j = 0; j < i; ++j) {
      yaw_span_rad = std::max(
        yaw_span_rad,
        std::abs(wrapToPi(observations[i].yaw - observations[j].yaw)));
      pitch_span_rad = std::max(
        pitch_span_rad,
        std::abs(observations[i].pitch - observations[j].pitch));
    }
  }
  coverage.yaw_span_deg = yaw_span_rad * kRadToDeg;
  coverage.pitch_span_deg = pitch_span_rad * kRadToDeg;

  // Angle-spread aspect ratio: 0 means all samples lie on a line (only one
  // axis moved), 1 means a balanced 2D spread.
  Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
  const Eigen::Vector2d mean(
    (Eigen::Map<const Eigen::VectorXd>(
      coverage.relative_yaw_deg.data(), coverage.relative_yaw_deg.size())).mean(),
    (Eigen::Map<const Eigen::VectorXd>(
      coverage.relative_pitch_deg.data(), coverage.relative_pitch_deg.size())).mean());
  for (size_t i = 0; i < observations.size(); ++i) {
    const Eigen::Vector2d v(
      coverage.relative_yaw_deg[i] - mean.x(),
      coverage.relative_pitch_deg[i] - mean.y());
    covariance += v * v.transpose();
  }
  if (observations.size() > 1) {
    covariance /= static_cast<double>(observations.size() - 1);
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eigen_solver(covariance);
  if (eigen_solver.info() == Eigen::Success) {
    const double low = std::max(0.0, eigen_solver.eigenvalues()(0));
    const double high = std::max(0.0, eigen_solver.eigenvalues()(1));
    if (high > 1e-12) {
      coverage.spread_ratio = std::sqrt(low / high);
    }
  }

  if (observations.size() >= 2 && options_.grid_yaw_deg > 0.0 &&
    options_.grid_pitch_deg > 0.0)
  {
    const double min_yaw = *std::min_element(
      coverage.relative_yaw_deg.begin(), coverage.relative_yaw_deg.end());
    const double min_pitch = *std::min_element(
      coverage.relative_pitch_deg.begin(), coverage.relative_pitch_deg.end());
    std::set<std::pair<int, int>> cells;
    for (size_t i = 0; i < observations.size(); ++i) {
      const int yaw_bin = static_cast<int>(
        std::floor((coverage.relative_yaw_deg[i] - min_yaw) / options_.grid_yaw_deg));
      const int pitch_bin = static_cast<int>(
        std::floor((coverage.relative_pitch_deg[i] - min_pitch) / options_.grid_pitch_deg));
      cells.emplace(yaw_bin, pitch_bin);
    }
    coverage.grid_cells = static_cast<int>(cells.size());
  }

  if (coverage.sample_count < options_.min_samples) {
    std::ostringstream stream;
    stream << "Need " << (options_.min_samples - coverage.sample_count) << " more sample(s)";
    coverage.issues.push_back(stream.str());
  }
  // IMU values arrive as float32, so a sweep that is mathematically exactly
  // at the threshold can be a few 1e-7 degrees short.  Keep the gate friendly
  // to that quantization instead of showing "15.0 deg" while still refusing.
  constexpr double kAngleEpsilonDeg = 1e-6;
  if (coverage.yaw_span_deg + kAngleEpsilonDeg < options_.min_yaw_span_deg) {
    std::ostringstream stream;
    stream << "Increase yaw span to at least " << options_.min_yaw_span_deg << " deg";
    coverage.issues.push_back(stream.str());
  }
  if (coverage.pitch_span_deg + kAngleEpsilonDeg < options_.min_pitch_span_deg) {
    std::ostringstream stream;
    stream << "Increase pitch span to at least " << options_.min_pitch_span_deg << " deg";
    coverage.issues.push_back(stream.str());
  }
  if (coverage.grid_cells < options_.min_grid_cells) {
    std::ostringstream stream;
    stream << "Cover at least " << options_.min_grid_cells << " yaw/pitch grid cells";
    coverage.issues.push_back(stream.str());
  }
  coverage.ready = coverage.issues.empty();
  return coverage;
}

CalibrationResult HandEyeSolver::solve(const std::vector<Observation> & observations,
                                       const CameraIntrinsics & intrinsics,
                                       const CalibrationContext & context) const
{
  CalibrationResult result;
  result.marker_size_m = context.marker_size_m;
  result.coverage = evaluateCoverage(observations);
  result.sample_count = static_cast<int>(observations.size());

  std::string target_error;
  if (!validateTargetContext(context, &target_error)) {
    result.message = "Invalid target configuration: " + target_error;
    return result;
  }
  if (observations.size() < 4) {
    result.message = "At least 4 valid observations are required";
    return result;
  }
  if (!intrinsics.valid()) {
    result.message = "Valid camera intrinsics are required";
    return result;
  }

  const bool board = isBoardTarget(context);
  std::vector<Observation> used_observations;
  std::vector<Pose> base_from_pitch;
  std::vector<Pose> cam_from_target;

  for (const auto & source : observations) {
    if (source.image_points.size() < 4) {
      continue;
    }
    Observation observation = source;
    if (observation.object_points.size() != observation.image_points.size()) {
      // Backwards-friendly fallback: a four-corner single-tag observation can
      // reconstruct its object points from the marker size.
      if (!board && observation.image_points.size() == 4) {
        observation.object_points = makeMarkerObjectPoints(context.marker_size_m);
        if (observation.marker_ids.empty()) {
          observation.marker_ids.push_back(context.marker_id);
        }
      } else {
        continue;
      }
    }

    Pose T_cam_target;
    double pnp_error = 0.0;
    const bool square_marker = !board && observation.image_points.size() == 4;
    if (!solvePlanarTargetPose(
        observation.image_points, observation.object_points, intrinsics,
        square_marker, &T_cam_target, &pnp_error))
    {
      continue;
    }
    used_observations.push_back(std::move(observation));
    base_from_pitch.push_back(poseFromRzRy(
      used_observations.back().yaw, used_observations.back().pitch));
    cam_from_target.push_back(T_cam_target);
  }

  if (used_observations.size() < 4) {
    result.message = "Fewer than 4 observations could be initialized by PnP";
    result.sample_count = static_cast<int>(used_observations.size());
    return result;
  }
  result.sample_count = static_cast<int>(used_observations.size());
  result.coverage = evaluateCoverage(used_observations);

  Pose X_init;
  std::string init_error;
  if (!calibrateHandEyeInitial(base_from_pitch, cam_from_target, &X_init, &init_error)) {
    result.message = init_error;
    return result;
  }

  State state;
  state.X = X_init;
  std::vector<Pose> target_poses;
  target_poses.reserve(used_observations.size());
  for (size_t i = 0; i < used_observations.size(); ++i) {
    target_poses.push_back(base_from_pitch[i] * state.X * cam_from_target[i]);
  }
  state.M = averagePoses(target_poses);

  if (!solveLevenbergMarquardt(
      &state, base_from_pitch, used_observations, intrinsics, options_))
  {
    result.message = "Nonlinear refinement failed";
    return result;
  }

  result.success = true;
  result.T_pitch_camera_optical = state.X;
  result.T_base_target = state.M;

  const Pose T_camera_link_optical =
    poseFromRpyDeg(
    context.camera_link_to_optical_rpy_deg.size() == 3 ?
    context.camera_link_to_optical_rpy_deg[0] : -90.0,
    context.camera_link_to_optical_rpy_deg.size() == 3 ?
    context.camera_link_to_optical_rpy_deg[1] : 0.0,
    context.camera_link_to_optical_rpy_deg.size() == 3 ?
    context.camera_link_to_optical_rpy_deg[2] : -90.0,
    Eigen::Vector3d::Zero());
  result.T_pitch_camera_link =
    state.X * T_camera_link_optical.inverse();

  // Per-view reprojection statistics.  Board observations may contain many
  // markers (and therefore many corners) per image.
  double total_sq = 0.0;
  double max_error = 0.0;
  int inlier_corners = 0;
  int inlier_views = 0;
  int total_corners = 0;
  result.per_view_rms_px.reserve(used_observations.size());
  result.per_view_max_px.reserve(used_observations.size());
  for (size_t i = 0; i < used_observations.size(); ++i) {
    const auto & observation = used_observations[i];
    const size_t point_count = observation.image_points.size();
    total_corners += static_cast<int>(point_count);
    const Pose T_cam_target = (base_from_pitch[i] * state.X).inverse() * state.M;
    std::vector<cv::Point2f> projected;
    const bool ok = projectObjectPoints(
      T_cam_target, observation.object_points, intrinsics, &projected);
    double view_sq = 0.0;
    double view_max = 0.0;
    for (size_t j = 0; j < point_count; ++j) {
      if (!ok) {
        view_max = 1e4;
        view_sq += 1e8;
        total_sq += 1e8;
        continue;
      }
      const double dx = projected[j].x - observation.image_points[j].x;
      const double dy = projected[j].y - observation.image_points[j].y;
      const double error = std::hypot(dx, dy);
      total_sq += dx * dx + dy * dy;
      view_sq += dx * dx + dy * dy;
      view_max = std::max(view_max, error);
      max_error = std::max(max_error, error);
      if (error <= options_.inlier_threshold_px) {
        ++inlier_corners;
      }
    }
    const double view_rms = point_count == 0 ? 0.0 : std::sqrt(view_sq / point_count);
    result.per_view_rms_px.push_back(view_rms);
    result.per_view_max_px.push_back(view_max);
    if (view_rms <= options_.inlier_threshold_px) {
      ++inlier_views;
    }
  }
  result.total_corners = total_corners;
  result.inlier_corners = inlier_corners;
  result.inlier_views = inlier_views;
  result.rms_px = total_corners == 0 ? 0.0 :
    std::sqrt(total_sq / static_cast<double>(total_corners));
  result.max_px = max_error;

  // Covariance and condition number from the final linearization.  The
  // condition number is computed after diagonal scaling so translation (m) and
  // rotation (rad) columns can be compared.
  {
    Eigen::Matrix<double, 12, 12> H;
    Eigen::Matrix<double, 12, 1> g;
    Eigen::MatrixXd J;
    Eigen::VectorXd residuals;
    double cost = 0.0;
    buildNormalEquations(
      state, base_from_pitch, used_observations, intrinsics,
      options_.huber_delta_px, &H, &g, &J, &residuals, &cost);
    const Eigen::Index m = residuals.size();
    if (m > 12) {
      double raw_sse = residuals.squaredNorm();
      const double sigma2 = raw_sse / static_cast<double>(m - 12);
      Eigen::Matrix<double, 12, 12> covariance =
        sigma2 * H.ldlt().solve(Eigen::Matrix<double, 12, 12>::Identity());
      if (covariance.allFinite()) {
        result.x_translation_std_m = Eigen::Vector3d(
          std::sqrt(std::max(0.0, covariance(3, 3))),
          std::sqrt(std::max(0.0, covariance(4, 4))),
          std::sqrt(std::max(0.0, covariance(5, 5))));
        result.x_rotation_std_deg = Eigen::Vector3d(
          std::sqrt(std::max(0.0, covariance(0, 0))),
          std::sqrt(std::max(0.0, covariance(1, 1))),
          std::sqrt(std::max(0.0, covariance(2, 2)))) * kRadToDeg;
      }
    }

    Eigen::Matrix<double, 12, 12> scaled = H;
    for (int k = 0; k < 12; ++k) {
      const double scale = std::sqrt(std::max(H(k, k), 1e-18));
      scaled.row(k) /= scale;
      scaled.col(k) /= scale;
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 12, 12>> eigensolver(scaled);
    if (eigensolver.info() == Eigen::Success) {
      const double low = std::max(eigensolver.eigenvalues().minCoeff(), 1e-18);
      const double high = eigensolver.eigenvalues().maxCoeff();
      result.condition_number = high / low;
      if (!std::isfinite(result.condition_number)) {
        result.condition_number = 1e12;
      }
      result.condition_number = std::min(result.condition_number, 1e12);
    }
  }

  std::vector<std::string> quality_issues = result.coverage.issues;
  if (result.rms_px > options_.max_rms_px) {
    std::ostringstream stream;
    stream << "RMS reprojection error " << result.rms_px << " px exceeds "
           << options_.max_rms_px << " px";
    quality_issues.push_back(stream.str());
  }
  if (result.inlier_views < options_.min_samples) {
    std::ostringstream stream;
    stream << "Only " << result.inlier_views << " views are below the inlier threshold";
    quality_issues.push_back(stream.str());
  }
  result.quality_ok = quality_issues.empty();
  if (result.quality_ok) {
    result.message = "Calibration converged and passed the coverage and reprojection checks";
  } else {
    result.message = "Calibration converged, but quality checks failed: " +
      joinIssues(quality_issues);
  }
  return result;
}

}  // namespace gimbal_handeye_calibration
