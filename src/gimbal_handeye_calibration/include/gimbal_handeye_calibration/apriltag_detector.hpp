#pragma once

#include <opencv2/core.hpp>

#include <memory>
#include <vector>

namespace gimbal_handeye_calibration
{

struct AprilTagDetection
{
  int id = -1;
  // Corners ordered TL, TR, BR, BL, matching the target object-point order.
  std::vector<cv::Point2f> corners;
  int hamming = 0;
  double decision_margin = 0.0;
};

// Thin wrapper around the native libapriltag detector.  Unlike OpenCV
// 4.5's detectMarkers, libapriltag can decode Kalibr AprilGrid targets whose
// tags have a 2-cell black border and whose black corner blocks touch the tag
// borders.  A 1-cell border family is also provided as a fallback.
class AprilTagDetector
{
public:
  AprilTagDetector();
  ~AprilTagDetector();

  AprilTagDetector(const AprilTagDetector &) = delete;
  AprilTagDetector & operator=(const AprilTagDetector &) = delete;

  // border_bits must be 1 or 2.
  bool detect(const cv::Mat & gray,
              int border_bits,
              std::vector<AprilTagDetection> * detections);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace gimbal_handeye_calibration
