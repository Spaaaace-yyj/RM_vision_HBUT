#include "gimbal_handeye_calibration/apriltag_detector.hpp"

#include <apriltag/apriltag.h>
#include <apriltag/common/image_u8.h>
#include <apriltag/tag36h11.h>

#include <algorithm>
#include <utility>

namespace gimbal_handeye_calibration
{
namespace
{
struct DetectorState
{
  apriltag_detector_t * detector = nullptr;
  apriltag_family_t * family = nullptr;
};

void initializeDetector(DetectorState * state, bool two_cell_border)
{
  state->family = tag36h11_create();
  if (two_cell_border) {
    // The standard tag36h11 family has one black border cell (width_at_border
    // = 8 for 6 data bits + 2 border cells).  Kalibr's AprilGrid target prints
    // two black border cells, so add one more cell on every side and shift the
    // data-bit sampling positions accordingly.
    state->family->width_at_border += 2;
    state->family->total_width += 2;
    for (uint32_t i = 0; i < state->family->nbits; ++i) {
      state->family->bit_x[i] += 1;
      state->family->bit_y[i] += 1;
    }
  }

  state->detector = apriltag_detector_create();
  apriltag_detector_add_family_bits(state->detector, state->family, 2);
  state->detector->quad_decimate = 1.0f;
  state->detector->quad_sigma = 0.0f;
  state->detector->refine_edges = 1;
  state->detector->decode_sharpening = 0.25f;
}

void destroyDetector(DetectorState * state)
{
  if (state->detector != nullptr) {
    apriltag_detector_destroy(state->detector);
    state->detector = nullptr;
  }
  if (state->family != nullptr) {
    tag36h11_destroy(state->family);
    state->family = nullptr;
  }
}

}  // namespace

struct AprilTagDetector::Impl
{
  DetectorState one_cell;
  DetectorState two_cell;

  Impl()
  {
    initializeDetector(&one_cell, false);
    initializeDetector(&two_cell, true);
  }

  ~Impl()
  {
    destroyDetector(&one_cell);
    destroyDetector(&two_cell);
  }
};

AprilTagDetector::AprilTagDetector()
: impl_(std::make_unique<Impl>())
{
}

AprilTagDetector::~AprilTagDetector() = default;

bool AprilTagDetector::detect(const cv::Mat & gray,
                              int border_bits,
                              std::vector<AprilTagDetection> * detections)
{
  if (detections == nullptr || gray.empty() || gray.type() != CV_8UC1) {
    return false;
  }
  detections->clear();
  if (border_bits != 1 && border_bits != 2) {
    return false;
  }

  image_u8_t * image = image_u8_create(
    static_cast<uint32_t>(gray.cols), static_cast<uint32_t>(gray.rows));
  if (image == nullptr) {
    return false;
  }
  for (int y = 0; y < gray.rows; ++y) {
    const uint8_t * row = gray.ptr<uint8_t>(y);
    for (int x = 0; x < gray.cols; ++x) {
      image->buf[y * image->stride + x] = row[x];
    }
  }

  DetectorState * state =
    border_bits == 2 ? &impl_->two_cell : &impl_->one_cell;
  zarray_t * results = apriltag_detector_detect(state->detector, image);
  if (results == nullptr) {
    image_u8_destroy(image);
    return false;
  }

  const int count = zarray_size(results);
  detections->reserve(static_cast<size_t>(count));
  for (int i = 0; i < count; ++i) {
    apriltag_detection_t * detection = nullptr;
    zarray_get(results, i, &detection);
    if (detection == nullptr || detection->id < 0 || detection->hamming > 2) {
      continue;
    }
    AprilTagDetection output;
    output.id = detection->id;
    output.hamming = detection->hamming;
    output.decision_margin = detection->decision_margin;
    // libapriltag's p[] wraps counter-clockwise starting at the tag's
    // bottom-left corner: BL, BR, TR, TL.  Our target object points use the
    // OpenCV/ArUco order TL, TR, BR, BL, so reverse them.
    output.corners.reserve(4);
    for (int corner : {3, 2, 1, 0}) {
      output.corners.emplace_back(
        static_cast<float>(detection->p[corner][0]),
        static_cast<float>(detection->p[corner][1]));
    }
    detections->push_back(std::move(output));
  }

  apriltag_detections_destroy(results);
  image_u8_destroy(image);

  std::sort(
    detections->begin(), detections->end(),
    [](const AprilTagDetection & a, const AprilTagDetection & b) {
      return a.id < b.id;
    });
  return true;
}

}  // namespace gimbal_handeye_calibration
