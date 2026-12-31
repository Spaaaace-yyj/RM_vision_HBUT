// 2027 新装甲板（点阵屏）检测器实现 —— 纯传统视觉（OpenCV，无 DNN）
// 详见头文件说明。

#include "armor_detector/new_armor_detector.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "armor_detector/new_armor_glyphs.hpp"

namespace rm_auto_aim
{
namespace
{

// ---------------------------------------------------------------------------
// 常量：正视画布与官方 2027 新装甲点阵
// ---------------------------------------------------------------------------
constexpr int kCanonW = 225;  // 112.4 mm * 2 px/mm
constexpr int kCanonH = 199;  // 99.6 mm * 2 px/mm
constexpr double kPitch = 6.4;  // LED 间距 mm

struct Cell
{
  double x;  // mm，观察者右
  double z;  // mm，向上
};

// 物理点 (x,z) -> 正视画布像素 (u,v) 的投影变换（3x3 单应）：
//   [u,v,1]^T ~ H * [x,z,1]^T
// 实拍连续灯环退化为各向同性缩放+平移；仿真白点灯环由灯珠点云 DLT 拟合完整单应，
// 可完全吸收粗四边形的透视/长宽/倾斜误差（最终角点 = H_coarse^-1 * H_phys * 物理四角）。
struct RingFit
{
  bool valid = false;
  double score = -1e18;
  double h[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  // 调试量（等价缩放/偏移）
  double sx = 1.0, sy = 1.0, dx = 0.0, dy = 0.0;
  double ring_mean = 0.0;
  double gap_mean = 0.0;
  double outside_mean = 0.0;
};

inline RingFit makeScaleFit(
  double sx, double sy, double dx, double dy, double ring_w, double ring_h)
{
  RingFit f;
  f.valid = true;
  f.h[0] = (kCanonW - 1) / ring_w * sx;
  f.h[1] = 0.0;
  f.h[2] = 0.5 * (kCanonW - 1) + dx;
  f.h[3] = 0.0;
  f.h[4] = -(kCanonH - 1) / ring_h * sy;
  f.h[5] = 0.5 * (kCanonH - 1) + dy;
  f.h[6] = 0.0;
  f.h[7] = 0.0;
  f.h[8] = 1.0;
  f.sx = sx;
  f.sy = sy;
  f.dx = dx;
  f.dy = dy;
  return f;
}

inline void fitPoint(const RingFit & f, double x, double z, double & u, double & v)
{
  double w = f.h[6] * x + f.h[7] * z + f.h[8];
  if (std::abs(w) < 1e-9) {
    w = 1e-9;
  }
  u = (f.h[0] * x + f.h[1] * z + f.h[2]) / w;
  v = (f.h[3] * x + f.h[4] * z + f.h[5]) / w;
}

// 外圈 64 颗灯环 LED 中心（相对点阵中心，mm）
const std::vector<Cell> & ringLeds()
{
  static const std::vector<Cell> kRing = []() {
    std::vector<Cell> pts;
    for (int i = 0; i < 16; ++i) {
      const double x = (i - 7.5) * kPitch;
      pts.push_back({x, 7.5 * kPitch});
      pts.push_back({x, -7.5 * kPitch});
    }
    for (int j = 0; j < 14; ++j) {
      const double z = (j - 6.5) * kPitch;
      pts.push_back({-8.5 * kPitch, z});
      pts.push_back({8.5 * kPitch, z});
    }
    for (int sx = -1; sx <= 1; sx += 2) {
      for (int sz = -1; sz <= 1; sz += 2) {
        pts.push_back({sx * 8.0 * kPitch, sz * 7.0 * kPitch});
      }
    }
    return pts;
  }();
  return kRing;
}

// 相邻灯环 LED 之间的“缝隙”位置（用于衡量灯环对比度，尤其是仿真白点灯环）
const std::vector<Cell> & ringGaps()
{
  static const std::vector<Cell> kGaps = []() {
    std::vector<Cell> sorted = ringLeds();
    std::sort(sorted.begin(), sorted.end(), [](const Cell & a, const Cell & b) {
      return std::atan2(a.z, a.x) < std::atan2(b.z, b.x);
    });
    std::vector<Cell> gaps;
    const size_t n = sorted.size();
    for (size_t i = 0; i < n; ++i) {
      const Cell & a = sorted[i];
      const Cell & b = sorted[(i + 1) % n];
      gaps.push_back({0.5 * (a.x + b.x), 0.5 * (a.z + b.z)});
    }
    return gaps;
  }();
  return kGaps;
}

// 灯环各 LED 沿径向再向外偏移 margin mm 的位置（灯环外侧）。
// 对实拍连续亮环：正确的灯环网格处 ring 亮、外侧暗；若网格被缩小，外侧会落在亮环上，
// 用 ring_mean - outside_mean 作为拟合目标可避免“把数字/内部当灯环”的退化解。
const std::vector<Cell> & ringOutside(double margin)
{
  static std::vector<Cell> kOut;
  static double kMargin = -1.0;
  if (std::abs(margin - kMargin) > 1e-9) {
    kOut.clear();
    for (const Cell & c : ringLeds()) {
      const double r = std::hypot(c.x, c.z);
      if (r < 1e-6) {
        kOut.push_back(c);
      } else {
        kOut.push_back({c.x * (r + margin) / r, c.z * (r + margin) / r});
      }
    }
    kMargin = margin;
  }
  return kOut;
}

// 官方附录 3 点阵数字：12 行，1/3/4/7 列数 6/8/10/8，笔画宽 3 颗灯
struct DigitPattern
{
  std::vector<Cell> on;
  std::vector<Cell> off;
};

const char * kDigitRows[4][12] = {
  // 1
  {"...###", "..####", ".#####", "######", "##.###", "...###",
   "...###", "...###", "...###", "...###", "...###", "...###"},
  // 3
  {".######.", "########", "##....##", "......##", "......##", "..#####.",
   "..#####.", "......##", "......##", "##....##", "########", ".######."},
  // 4
  {".......##.", "......###.", ".....####.", "....#####.", "...##.###.", "..##..###.",
   ".##...###.", "##....###.", "##########", "##########", "......###.", "......###."},
  // 7
  {"########", "########", "########", ".....###", ".....###", ".....###",
   ".....###", ".....###", ".....###", ".....###", ".....###", ".....###"},
};
const double kDigitColOffset[4] = {-3.5, -3.5, -4.5, -3.5};
const char * kDigitNames[4] = {"1", "3", "4", "7"};

const std::array<DigitPattern, 4> & digitPatterns()
{
  static const std::array<DigitPattern, 4> kPatterns = []() {
    std::array<DigitPattern, 4> out;
    for (int d = 0; d < 4; ++d) {
      const int ncols = static_cast<int>(std::string(kDigitRows[d][0]).size());
      for (int r = 0; r < 12; ++r) {
        const std::string row(kDigitRows[d][r]);
        const double z = (5.5 - r) * kPitch;
        for (int c = 0; c < ncols; ++c) {
          const Cell cell{(c + kDigitColOffset[d]) * kPitch, z};
          if (row[static_cast<size_t>(c)] == '#') {
            out[d].on.push_back(cell);
          } else {
            out[d].off.push_back(cell);
          }
        }
      }
    }
    return out;
  }();
  return kPatterns;
}

// ---------------------------------------------------------------------------
// 小工具
// ---------------------------------------------------------------------------
inline double clampD(double v, double lo, double hi)
{
  return std::max(lo, std::min(hi, v));
}

// 在 CV_8U 图上以 (u,v) 为中心取 (2*rad+1)^2 窗口最大值
inline float sampleMax(const cv::Mat & img, double u, double v, int rad)
{
  const int ui = static_cast<int>(std::lround(u));
  const int vi = static_cast<int>(std::lround(v));
  const int x0 = std::max(0, ui - rad);
  const int x1 = std::min(img.cols, ui + rad + 1);
  const int y0 = std::max(0, vi - rad);
  const int y1 = std::min(img.rows, vi + rad + 1);
  if (x1 <= x0 || y1 <= y0) {
    return 0.0f;
  }
  float best = 0.0f;
  for (int y = y0; y < y1; ++y) {
    const uchar * row = img.ptr<uchar>(y);
    for (int x = x0; x < x1; ++x) {
      if (static_cast<float>(row[x]) > best) {
        best = static_cast<float>(row[x]);
      }
    }
  }
  return best;
}

void sampleCells(
  const cv::Mat & img, const std::vector<Cell> & cells, const RingFit & fit, int rad,
  std::vector<float> & out)
{
  out.resize(cells.size());
  for (size_t i = 0; i < cells.size(); ++i) {
    double u = 0.0, v = 0.0;
    fitPoint(fit, cells[i].x, cells[i].z, u, v);
    out[i] = sampleMax(img, u, v, rad);
  }
}

double percentile(std::vector<float> vals, double q)
{
  if (vals.empty()) {
    return 0.0;
  }
  const size_t idx = static_cast<size_t>(
    clampD(q * static_cast<double>(vals.size() - 1), 0.0, static_cast<double>(vals.size() - 1)));
  std::nth_element(vals.begin(), vals.begin() + static_cast<std::ptrdiff_t>(idx), vals.end());
  return vals[idx];
}

double meanOf(const std::vector<float> & v)
{
  if (v.empty()) {
    return 0.0;
  }
  double sum = 0.0;
  for (float x : v) {
    sum += x;
  }
  return sum / static_cast<double>(v.size());
}

// ---------------------------------------------------------------------------
// 几何：四边形排序 / 粗提取 / 边缘精修
// ---------------------------------------------------------------------------
void orderQuad(const cv::Point2f in[4], cv::Point2f out[4])
{
  cv::Point2f c(0, 0);
  for (int i = 0; i < 4; ++i) {
    c += in[i];
  }
  c *= 0.25f;
  std::array<int, 4> idx{{0, 1, 2, 3}};
  std::sort(idx.begin(), idx.end(), [&](int i, int j) {
    return std::atan2(in[i].y - c.y, in[i].x - c.x) <
           std::atan2(in[j].y - c.y, in[j].x - c.x);
  });
  cv::Point2f tmp[4];
  for (int i = 0; i < 4; ++i) {
    tmp[i] = in[idx[static_cast<size_t>(i)]];
  }
  // 以 x+y 最小者为左上角（画面基本正立；仅相机 roll 几度也能正确）
  int start = 0;
  float best = tmp[0].x + tmp[0].y;
  for (int i = 1; i < 4; ++i) {
    const float v = tmp[i].x + tmp[i].y;
    if (v < best) {
      best = v;
      start = i;
    }
  }
  for (int i = 0; i < 4; ++i) {
    out[i] = tmp[(start + i) % 4];
  }
}

struct Line
{
  double a = 0.0, b = 0.0, c = 0.0;  // a*x + b*y + c = 0
  bool valid = false;
};

Line fitLineRobust(const std::vector<cv::Point2f> & pts, double & resid_out)
{
  Line line;
  resid_out = 1e9;
  if (pts.size() < 5) {
    return line;
  }
  cv::Vec4f l;
  cv::fitLine(pts, l, cv::DIST_HUBER, 0, 0.01, 0.01);
  double vx = l[0], vy = l[1], x0 = l[2], y0 = l[3];
  double nrm = std::hypot(vx, vy);
  if (nrm < 1e-9) {
    return line;
  }
  vx /= nrm;
  vy /= nrm;
  double nx = -vy, ny = vx;
  std::vector<double> d;
  d.reserve(pts.size());
  for (const auto & p : pts) {
    d.push_back(std::abs((p.x - x0) * nx + (p.y - y0) * ny));
  }
  std::vector<double> sorted_d = d;
  std::nth_element(
    sorted_d.begin(), sorted_d.begin() + static_cast<std::ptrdiff_t>(sorted_d.size() / 2),
    sorted_d.end());
  const double med = sorted_d[sorted_d.size() / 2];
  const double thr = std::max(1.2, 2.0 * med);
  std::vector<cv::Point2f> inliers;
  for (size_t i = 0; i < pts.size(); ++i) {
    if (d[i] <= thr) {
      inliers.push_back(pts[i]);
    }
  }
  if (inliers.size() >= 5) {
    cv::Vec4f l2;
    cv::fitLine(inliers, l2, cv::DIST_L2, 0, 0.01, 0.01);
    vx = l2[0];
    vy = l2[1];
    x0 = l2[2];
    y0 = l2[3];
    nrm = std::hypot(vx, vy);
    if (nrm < 1e-9) {
      return line;
    }
    vx /= nrm;
    vy /= nrm;
    nx = -vy;
    ny = vx;
    d.clear();
    for (const auto & p : inliers) {
      d.push_back(std::abs((p.x - x0) * nx + (p.y - y0) * ny));
    }
    std::nth_element(
      d.begin(), d.begin() + static_cast<std::ptrdiff_t>(d.size() / 2), d.end());
    resid_out = d[d.size() / 2];
  } else {
    resid_out = med;
  }
  line.a = nx;
  line.b = ny;
  line.c = -(nx * x0 + ny * y0);
  line.valid = true;
  return line;
}

bool intersectLines(const Line & l1, const Line & l2, cv::Point2f & p)
{
  if (!l1.valid || !l2.valid) {
    return false;
  }
  const double det = l1.a * l2.b - l2.a * l1.b;
  if (std::abs(det) < 1e-9) {
    return false;
  }
  p.x = static_cast<float>((l1.b * l2.c - l1.c * l2.b) / det);
  p.y = static_cast<float>((l1.c * l2.a - l1.a * l2.c) / det);
  return std::isfinite(p.x) && std::isfinite(p.y);
}

// 沿四边法向找灯环外缘（局部峰值 * frac 等值线）并鲁棒拟合直线，求交得到亚像素四角
bool refineQuad(
  const cv::Mat & resp, const cv::Point2f coarse[4], const NewArmorDetector::Params & prm,
  cv::Point2f refined[4])
{
  Line lines[4];
  for (int e = 0; e < 4; ++e) {
    const cv::Point2f p0 = coarse[e];
    const cv::Point2f p1 = coarse[(e + 1) % 4];
    const cv::Point2f d = p1 - p0;
    const double L = std::hypot(d.x, d.y);
    if (L < 6.0) {
      return false;
    }
    const cv::Point2f u(static_cast<float>(d.x / L), static_cast<float>(d.y / L));
    cv::Point2f n(-u.y, u.x);
    const cv::Point2f mid = (p0 + p1) * 0.5f;
    cv::Point2f c(0, 0);
    for (int i = 0; i < 4; ++i) {
      c += coarse[i];
    }
    c *= 0.25f;
    if (n.dot(mid - c) < 0) {
      n = -n;
    }
    const double R = clampD(
      std::max(prm.edge_min_search_px, prm.edge_search_frac * L),
      0.35 * std::min(L, 80.0), prm.edge_max_search_px);
    const int nsteps = static_cast<int>(std::lround(2.0 * R / 0.5)) + 1;
    std::vector<cv::Point2f> edge_pts;
    edge_pts.reserve(static_cast<size_t>(prm.edge_samples));
    for (int k = 0; k < prm.edge_samples; ++k) {
      const double t = 0.12 + (0.88 - 0.12) * static_cast<double>(k) /
                               static_cast<double>(std::max(1, prm.edge_samples - 1));
      const cv::Point2f base = p0 + u * static_cast<float>(t * L);
      std::vector<float> vals(static_cast<size_t>(nsteps));
      float peak = 0.0f;
      for (int q = 0; q < nsteps; ++q) {
        const double s = -R + 0.5 * q;
        const float v = sampleMax(
          resp, base.x + n.x * s, base.y + n.y * s, 0);
        vals[static_cast<size_t>(q)] = v;
        if (v > peak) {
          peak = v;
        }
      }
      if (peak < prm.edge_min_peak) {
        continue;
      }
      const float thr = static_cast<float>(prm.edge_peak_frac) * peak;
      int idx = -1;
      for (int q = nsteps - 1; q >= 1; --q) {
        if (vals[static_cast<size_t>(q)] >= thr && q == nsteps - 1) {
          idx = q;
          break;
        }
        if (vals[static_cast<size_t>(q)] < thr && vals[static_cast<size_t>(q - 1)] >= thr) {
          idx = q;
          break;
        }
      }
      if (idx < 0) {
        continue;
      }
      double s_cross = -R + 0.5 * idx;
      if (idx < nsteps - 1 || vals[static_cast<size_t>(idx)] < thr) {
        const double v0 = vals[static_cast<size_t>(idx)];
        const double v1 = vals[static_cast<size_t>(idx - 1)];
        if (v1 > v0) {
          s_cross = (-R + 0.5 * idx) + (thr - v0) / (v1 - v0) * (-0.5);
        }
      }
      edge_pts.emplace_back(
        static_cast<float>(base.x + n.x * s_cross), static_cast<float>(base.y + n.y * s_cross));
    }
    double resid = 0.0;
    lines[e] = fitLineRobust(edge_pts, resid);
    if (!lines[e].valid || resid > 3.0) {
      return false;
    }
  }
  for (int k = 0; k < 4; ++k) {
    cv::Point2f p;
    if (!intersectLines(lines[(k + 3) % 4], lines[k], p)) {
      return false;
    }
    refined[k] = p;
  }
  // 合理性检查：角点不能离粗角点太远；四边形必须凸且同向
  double max_side = 0.0;
  for (int k = 0; k < 4; ++k) {
    max_side = std::max(
      max_side, static_cast<double>(cv::norm(coarse[k] - coarse[(k + 1) % 4])));
    if (static_cast<double>(cv::norm(refined[k] - coarse[k])) > std::max(0.6 * max_side, 40.0)) {
      return false;
    }
  }
  double sign = 0.0;
  for (int k = 0; k < 4; ++k) {
    const cv::Point2f a = refined[(k + 1) % 4] - refined[k];
    const cv::Point2f b = refined[(k + 2) % 4] - refined[(k + 1) % 4];
    const double cr = static_cast<double>(a.x) * b.y - static_cast<double>(a.y) * b.x;
    if (std::abs(cr) < 1e-3) {
      return false;
    }
    if (sign == 0.0) {
      sign = cr;
    } else if (cr * sign <= 0) {
      return false;
    }
  }
  return true;
}

// 用凸包/四边形近似从轮廓得到粗四边形
bool coarseQuadFromContour(
  const std::vector<cv::Point> & cnt, cv::Point2f quad[4], double & area_out)
{
  area_out = cv::contourArea(cnt);
  std::vector<cv::Point> hull;
  cv::convexHull(cnt, hull);
  if (hull.size() < 3) {
    return false;
  }
  const double peri = cv::arcLength(hull, true);
  static const double kEps[] = {0.02, 0.03, 0.04, 0.05, 0.07, 0.09, 0.12};
  for (double eps : kEps) {
    std::vector<cv::Point> approx;
    cv::approxPolyDP(hull, approx, eps * peri, true);
    if (approx.size() == 4) {
      cv::Point2f raw[4];
      for (int i = 0; i < 4; ++i) {
        raw[i] = cv::Point2f(
          static_cast<float>(approx[static_cast<size_t>(i)].x),
          static_cast<float>(approx[static_cast<size_t>(i)].y));
      }
      orderQuad(raw, quad);
      return true;
    }
  }
  cv::RotatedRect rr = cv::minAreaRect(hull);
  cv::Point2f raw[4];
  rr.points(raw);
  orderQuad(raw, quad);
  return true;
}

// 四边形面积/凸性检查
bool validQuad(const cv::Point2f q[4], double min_side, double max_side, double min_aspect,
               double max_aspect)
{
  for (int k = 0; k < 4; ++k) {
    const double side = cv::norm(q[k] - q[(k + 1) % 4]);
    if (!std::isfinite(side) || side < min_side || side > max_side) {
      return false;
    }
  }
  const double w = 0.5 * (cv::norm(q[1] - q[0]) + cv::norm(q[2] - q[3]));
  const double h = 0.5 * (cv::norm(q[3] - q[0]) + cv::norm(q[2] - q[1]));
  if (h < 1e-6) {
    return false;
  }
  const double ar = w / h;
  if (ar < min_aspect || ar > max_aspect) {
    return false;
  }
  double sign = 0.0;
  for (int k = 0; k < 4; ++k) {
    const cv::Point2f a = q[(k + 1) % 4] - q[k];
    const cv::Point2f b = q[(k + 2) % 4] - q[(k + 1) % 4];
    const double cr = static_cast<double>(a.x) * b.y - static_cast<double>(a.y) * b.x;
    if (std::abs(cr) < 1e-4) {
      return false;
    }
    if (sign == 0.0) {
      sign = cr;
    } else if (cr * sign <= 0) {
      return false;
    }
  }
  return true;
}

// 图内四边形区域均值
double meanInQuad(const cv::Mat & map, const cv::Point2f q[4])
{
  float minx = q[0].x, maxx = q[0].x, miny = q[0].y, maxy = q[0].y;
  for (int i = 1; i < 4; ++i) {
    minx = std::min(minx, q[i].x);
    maxx = std::max(maxx, q[i].x);
    miny = std::min(miny, q[i].y);
    maxy = std::max(maxy, q[i].y);
  }
  const int x0 = std::max(0, static_cast<int>(std::floor(minx)));
  const int y0 = std::max(0, static_cast<int>(std::floor(miny)));
  const int x1 = std::min(map.cols, static_cast<int>(std::ceil(maxx)) + 1);
  const int y1 = std::min(map.rows, static_cast<int>(std::ceil(maxy)) + 1);
  if (x1 <= x0 || y1 <= y0) {
    return 0.0;
  }
  cv::Mat mask = cv::Mat::zeros(y1 - y0, x1 - x0, CV_8U);
  std::vector<cv::Point> pts;
  pts.reserve(4);
  for (int i = 0; i < 4; ++i) {
    pts.emplace_back(static_cast<int>(std::lround(q[i].x)) - x0,
                     static_cast<int>(std::lround(q[i].y)) - y0);
  }
  cv::fillConvexPoly(mask, pts, 255);
  const int n = cv::countNonZero(mask);
  if (n <= 0) {
    return 0.0;
  }
  cv::Mat roi = map(cv::Rect(x0, y0, x1 - x0, y1 - y0));
  return cv::mean(roi, mask)[0];
}

// 实拍/饱和亮环：最大化 ring 响应、同时惩罚灯环外侧
// （避免把数字或内部当灯环的“缩小”退化解；实拍连续亮环 gap 不敏感，用 outside 更稳）
RingFit fitRingResp(const cv::Mat & rect, const NewArmorDetector::Params & prm)
{
  const double rw = prm.ring_outer_width_mm;
  const double rh = prm.ring_outer_height_mm;
  const auto & ring = ringLeds();
  const auto & gaps = ringGaps();
  const auto & outside = ringOutside(prm.outside_margin_mm);
  std::vector<float> rv, gv, ov;
  rv.reserve(ring.size());
  gv.reserve(gaps.size());
  ov.reserve(outside.size());

  auto eval = [&](double s, double dx, double dy) {
    RingFit f = makeScaleFit(s, s, dx, dy, rw, rh);
    sampleCells(rect, ring, f, 1, rv);
    sampleCells(rect, gaps, f, 1, gv);
    sampleCells(rect, outside, f, 1, ov);
    f.ring_mean = meanOf(rv);
    f.gap_mean = meanOf(gv);
    f.outside_mean = meanOf(ov);
    f.score = f.ring_mean - f.outside_mean;
    return f;
  };

  RingFit best = eval(1.0, 0.0, 0.0);
  // 粗搜索
  for (double s = prm.ring_scale_min; s <= prm.ring_scale_max + 1e-9; s += 0.05) {
    for (double dx = -12.0; dx <= 12.0; dx += 4.0) {
      for (double dy = -12.0; dy <= 12.0; dy += 4.0) {
        const RingFit r = eval(s, dx, dy);
        if (r.score > best.score) {
          best = r;
        }
      }
    }
  }
  // 细搜索
  const double s0 = best.sx, dx0 = best.dx, dy0 = best.dy;
  for (double s = s0 - 0.05; s <= s0 + 0.05 + 1e-9; s += 0.01) {
    for (double dx = dx0 - 4.0; dx <= dx0 + 4.0 + 1e-9; dx += 1.0) {
      for (double dy = dy0 - 4.0; dy <= dy0 + 4.0 + 1e-9; dy += 1.0) {
        const RingFit r = eval(s, dx, dy);
        if (r.score > best.score) {
          best = r;
        }
      }
    }
  }
  return best;
}

// 仿真/白点灯环：LED 灯珠在 white 图上是一颗颗紧凑白点。
// 1) 白点连通域质心的外接范围反推初始缩放/偏移（LED 中心外接 108.8 x 96 mm）；
// 2) 最近邻把 64 个灯环 LED 与白点配对，最小二乘拟合 物理(x,z)->画布(u,v) 的完整仿射；
//    这样即使粗四边形被 bloom/相邻板拉偏，灯环网格仍能准确恢复。
RingFit fitRingByDots(const cv::Mat & rwhite, const NewArmorDetector::Params & prm)
{
  RingFit fail;
  fail.valid = false;
  const auto & ring = ringLeds();
  const auto & gaps = ringGaps();
  const double rw = prm.ring_outer_width_mm;
  const double rh = prm.ring_outer_height_mm;

  cv::Mat mask = rwhite > prm.white_dot_thres;
  cv::Mat labels, stats, centroids;
  const int n = cv::connectedComponentsWithStats(mask, labels, stats, centroids, 8, CV_32S);
  std::vector<cv::Point2f> dots;
  dots.reserve(static_cast<size_t>(n));
  for (int i = 1; i < n; ++i) {
    const int area = stats.at<int>(i, cv::CC_STAT_AREA);
    const int w = stats.at<int>(i, cv::CC_STAT_WIDTH);
    const int h = stats.at<int>(i, cv::CC_STAT_HEIGHT);
    if (area < 3 || area > 500 || w > 40 || h > 40) {
      continue;
    }
    dots.emplace_back(
      static_cast<float>(centroids.at<double>(i, 0)),
      static_cast<float>(centroids.at<double>(i, 1)));
  }
  if (static_cast<int>(dots.size()) < prm.min_white_dots) {
    return fail;
  }
  float minx = dots[0].x, maxx = dots[0].x, miny = dots[0].y, maxy = dots[0].y;
  for (const auto & p : dots) {
    minx = std::min(minx, p.x);
    maxx = std::max(maxx, p.x);
    miny = std::min(miny, p.y);
    maxy = std::max(maxy, p.y);
  }
  // 灯环 LED 中心外接：水平 ±54.4mm（108.8），竖直 ±48mm（96）
  const double sx_per_mm = (kCanonW - 1) / rw;
  const double sy_per_mm = (kCanonH - 1) / rh;
  double sx = (maxx - minx) / (108.8 * sx_per_mm);
  double sy = (maxy - miny) / (96.0 * sy_per_mm);
  double dx = 0.5 * (minx + maxx) - 0.5 * (kCanonW - 1);
  double dy = 0.5 * (miny + maxy) - 0.5 * (kCanonH - 1);
  if (sx < 0.2 || sy < 0.2 || sx > 2.0 || sy > 2.0 || sx / sy < 0.55 || sx / sy > 1.8) {
    return fail;
  }
  RingFit fit = makeScaleFit(sx, sy, dx, dy, rw, rh);

  // 迭代最近邻 + 最小二乘仿射
  auto matchRingDots = [&](const RingFit & f, std::vector<cv::Point2f> & src_pts,
                           std::vector<cv::Point2f> & dst_pts) {
    src_pts.clear();
    dst_pts.clear();
    const double avg_s = 0.5 * (f.sx + f.sy);
    const double match_r = clampD(0.55 * 12.8 * avg_s, 3.5, 9.0);
    std::vector<bool> used(dots.size(), false);
    for (size_t k = 0; k < ring.size(); ++k) {
      double pu = 0.0, pv = 0.0;
      fitPoint(f, ring[k].x, ring[k].z, pu, pv);
      int best_j = -1;
      double best_d = match_r * match_r;
      for (size_t j = 0; j < dots.size(); ++j) {
        if (used[j]) continue;
        const double ddx = dots[j].x - pu;
        const double ddy = dots[j].y - pv;
        const double d2 = ddx * ddx + ddy * ddy;
        if (d2 < best_d) {
          best_d = d2;
          best_j = static_cast<int>(j);
        }
      }
      if (best_j >= 0) {
        used[static_cast<size_t>(best_j)] = true;
        src_pts.emplace_back(static_cast<float>(ring[k].x), static_cast<float>(ring[k].z));
        dst_pts.push_back(dots[static_cast<size_t>(best_j)]);
      }
    }
  };

  // 迭代：稳健的仿射最小二乘（6 自由度，不会像边界点单应 RANSAC 那样退化）
  std::vector<cv::Point2f> src_pts, dst_pts;
  for (int iter = 0; iter < 4; ++iter) {
    matchRingDots(fit, src_pts, dst_pts);
    if (src_pts.size() < 24) {
      return fail;
    }
    cv::Mat A(3, 3, CV_64F, cv::Scalar(0));
    cv::Mat bu(3, 1, CV_64F, cv::Scalar(0));
    cv::Mat bv(3, 1, CV_64F, cv::Scalar(0));
    for (size_t i = 0; i < src_pts.size(); ++i) {
      const double x = src_pts[i].x, z = src_pts[i].y;
      const double u = dst_pts[i].x, v = dst_pts[i].y;
      const double p[3] = {x, z, 1.0};
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
          A.at<double>(r, c) += p[r] * p[c];
        }
        bu.at<double>(r, 0) += p[r] * u;
        bv.at<double>(r, 0) += p[r] * v;
      }
    }
    cv::Mat xu, xv;
    if (!cv::solve(A, bu, xu, cv::DECOMP_SVD) || !cv::solve(A, bv, xv, cv::DECOMP_SVD)) {
      return fail;
    }
    const double a = xu.at<double>(0, 0), tx = xu.at<double>(2, 0);
    const double d = xv.at<double>(1, 0), ty = xv.at<double>(2, 0);
    const double nsx = a * rw / (kCanonW - 1);
    const double nsy = -d * rh / (kCanonH - 1);
    if (!std::isfinite(nsx) || !std::isfinite(nsy) || nsx < 0.2 || nsy < 0.2 || nsx > 2.0 ||
        nsy > 2.0 || nsx / nsy < 0.45 || nsx / nsy > 2.2) {
      return fail;
    }
    fit = makeScaleFit(nsx, nsy, tx - 0.5 * (kCanonW - 1), ty - 0.5 * (kCanonH - 1), rw, rh);
  }

  // 最终：在稳定的仿射匹配上做一次 RANSAC 单应，修正透视/粗四边形畸变；
  // 若单应结果与仿射相差过大或把四角映射到画布外，则退回仿射，保证不会发散。
  {
    matchRingDots(fit, src_pts, dst_pts);
    if (src_pts.size() >= 24) {
      // 固定 RNG 种子保证同一帧结果可复现
      cv::theRNG().state = 0x5eed1234ULL;
      std::vector<uchar> inliers;
      cv::Mat H = cv::findHomography(src_pts, dst_pts, cv::RANSAC, 1.5, inliers);
      int n_inl = 0;
      for (uchar v : inliers) {
        if (v) ++n_inl;
      }
      if (n_inl >= 32) {
        std::vector<cv::Point2f> si, di;
        si.reserve(static_cast<size_t>(n_inl));
        di.reserve(static_cast<size_t>(n_inl));
        for (size_t i = 0; i < inliers.size(); ++i) {
          if (inliers[i]) {
            si.push_back(src_pts[i]);
            di.push_back(dst_pts[i]);
          }
        }
        cv::Mat H2 = cv::findHomography(si, di, 0);
        if (!H2.empty() && H2.rows == 3 && H2.cols == 3) {
          H = H2;
        }
      }
      if (!H.empty() && H.rows == 3 && H.cols == 3) {
        cv::Mat Hd;
        H.convertTo(Hd, CV_64F);
        RingFit hf = fit;
        for (int i = 0; i < 9; ++i) {
          hf.h[i] = Hd.at<double>(i / 3, i % 3);
        }
        const double cpx[4] = {-rw * 0.5, rw * 0.5, rw * 0.5, -rw * 0.5};
        const double cpz[4] = {rh * 0.5, rh * 0.5, -rh * 0.5, -rh * 0.5};
        bool sane = true;
        double max_diff = 0.0;
        for (int k = 0; k < 4; ++k) {
          double ua = 0.0, va = 0.0, uh = 0.0, vh = 0.0;
          fitPoint(fit, cpx[k], cpz[k], ua, va);
          fitPoint(hf, cpx[k], cpz[k], uh, vh);
          if (!std::isfinite(uh) || !std::isfinite(vh) || uh < -40.0 || uh > kCanonW + 40.0 ||
              vh < -40.0 || vh > kCanonH + 40.0) {
            sane = false;
          }
          max_diff = std::max(max_diff, std::hypot(uh - ua, vh - va));
        }
        if (sane && max_diff < 25.0) {
          fit = hf;
        }
      }
    }
  }
  // 调试量：中心点与 x/z 方向等效缩放
  {
    double u0 = 0.0, v0 = 0.0, ux = 0.0, vx = 0.0, uz = 0.0, vz = 0.0;
    fitPoint(fit, 0.0, 0.0, u0, v0);
    fitPoint(fit, 10.0, 0.0, ux, vx);
    fitPoint(fit, 0.0, 10.0, uz, vz);
    fit.dx = u0 - 0.5 * (kCanonW - 1);
    fit.dy = v0 - 0.5 * (kCanonH - 1);
    fit.sx = std::hypot(ux - u0, vx - v0) / 10.0 * rw / (kCanonW - 1);
    fit.sy = std::hypot(uz - u0, vz - v0) / 10.0 * rh / (kCanonH - 1);
    if (!std::isfinite(fit.sx) || !std::isfinite(fit.sy) || fit.sx < 0.2 || fit.sy < 0.2 ||
        fit.sx > 2.0 || fit.sy > 2.0 || fit.sx / fit.sy < 0.45 || fit.sx / fit.sy > 2.2) {
      return fail;
    }
  }

  // 灯环统计（白点环 gap 用窄窗口）
  std::vector<float> rv, gv;
  sampleCells(rwhite, ring, fit, prm.cell_radius, rv);
  sampleCells(rwhite, gaps, fit, 0, gv);
  fit.ring_mean = meanOf(rv);
  fit.gap_mean = meanOf(gv);
  fit.outside_mean = 0.0;
  fit.score = fit.ring_mean - fit.gap_mean;
  fit.valid = true;
  return fit;
}

// ---------------------------------------------------------------------------
// 绘制辅助：中文位图字形
// ---------------------------------------------------------------------------
void drawGlyph(
  cv::Mat & img, const std::uint32_t * rows, int gw, int gh, int x, int y, double scale,
  const cv::Scalar & color)
{
  for (int r = 0; r < gh; ++r) {
    const std::uint32_t bits = rows[r];
    for (int c = 0; c < gw; ++c) {
      if ((bits >> (gw - 1 - c)) & 1u) {
        const int x0 = x + static_cast<int>(std::floor(c * scale));
        const int y0 = y + static_cast<int>(std::floor(r * scale));
        const int x1 = x + static_cast<int>(std::floor((c + 1) * scale));
        const int y1 = y + static_cast<int>(std::floor((r + 1) * scale));
        cv::rectangle(img, cv::Rect(x0, y0, std::max(1, x1 - x0), std::max(1, y1 - y0)), color,
                      cv::FILLED);
      }
    }
  }
}

struct GlyphRef
{
  const std::uint32_t * rows;
  int w;
};

GlyphRef digitGlyph(const std::string & number)
{
  using namespace new_armor_glyphs;
  if (number == "1") return {kOne, kOneWidth};
  if (number == "3") return {kThree, kThreeWidth};
  if (number == "4") return {kFour, kFourWidth};
  if (number == "7") return {kSeven, kSevenWidth};
  return {nullptr, 0};
}

// 画 “红 1 号 / 蓝 7 号”
void drawLabel(
  cv::Mat & img, int x, int y, int color, const std::string & number, double scale,
  const cv::Scalar & text_color, const cv::Scalar & shadow_color)
{
  using namespace new_armor_glyphs;
  GlyphRef color_glyph = color == RED ? GlyphRef{kRed, kRedWidth} : GlyphRef{kBlue, kBlueWidth};
  GlyphRef number_glyph = digitGlyph(number);
  GlyphRef hao_glyph{kHao, kHaoWidth};
  const int gap = static_cast<int>(std::lround(5.0 * scale));
  const int gh = static_cast<int>(std::lround(kGlyphHeight * scale));
  int cursor = x;
  auto put = [&](GlyphRef g, int yy, const cv::Scalar & col) {
    if (g.rows == nullptr) {
      cursor += gap;
      return;
    }
    drawGlyph(img, g.rows, g.w, kGlyphHeight, cursor, yy, scale, col);
    cursor += static_cast<int>(std::lround(g.w * scale)) + gap;
  };
  // 先描边再填色
  int sx = x + std::max(1, static_cast<int>(std::lround(1.5 * scale)));
  int sy = y + std::max(1, static_cast<int>(std::lround(1.5 * scale)));
  cursor = sx;
  put(color_glyph, sy, shadow_color);
  put(number_glyph, sy, shadow_color);
  put(hao_glyph, sy, shadow_color);
  (void)gh;
  cursor = x;
  put(color_glyph, y, text_color);
  put(number_glyph, y, text_color);
  put(hao_glyph, y, text_color);
}

// ---------------------------------------------------------------------------
// 候选评估
// ---------------------------------------------------------------------------
struct CandidateEval
{
  bool accepted = false;
  NewArmorDetector::DebugDetection dbg;
  double confidence = 0.0;
};

CandidateEval evaluateCandidate(
  const cv::Mat & resp, const cv::Mat & white, const cv::Mat & red_map,
  const cv::Mat & blue_map, const cv::Point2f quad[4],
  const NewArmorDetector::Params & prm)
{
  CandidateEval out;
  const double rw = prm.ring_outer_width_mm;
  const double rh = prm.ring_outer_height_mm;

  // 正视图变换
  std::vector<cv::Point2f> src(quad, quad + 4);
  std::vector<cv::Point2f> dst = {
    cv::Point2f(0, 0), cv::Point2f(kCanonW - 1, 0), cv::Point2f(kCanonW - 1, kCanonH - 1),
    cv::Point2f(0, kCanonH - 1)};
  const cv::Mat H = cv::getPerspectiveTransform(src, dst);
  cv::Mat rresp, rwhite;
  cv::warpPerspective(resp, rresp, H, cv::Size(kCanonW, kCanonH), cv::INTER_LINEAR);
  cv::warpPerspective(white, rwhite, H, cv::Size(kCanonW, kCanonH), cv::INTER_LINEAR);

  // 灯环网格拟合：
  //   1) 先在 white 图上找“白点灯环”（仿真 HDR：灯珠接近白色，白点独立、最稳最快）；
  //   2) 若白点不成立（实拍饱和红/蓝灯环），再在 resp 图上做 ring/outside 对比度拟合。
  bool used_white = false;
  RingFit fit;
  {
    const RingFit fit_white = fitRingByDots(rwhite, prm);
    if (fit_white.valid) {
      std::vector<float> rv, gv;
      sampleCells(rwhite, ringLeds(), fit_white, prm.cell_radius, rv);
      sampleCells(rwhite, ringGaps(), fit_white, 0, gv);
      const double wp = percentile(rv, 0.75);
      const double rmean = meanOf(rv);
      const double gmean = meanOf(gv);
      int cov = 0;
      for (float v : rv) {
        if (v > 0.35 * wp) ++cov;
      }
      if (wp >= prm.min_ring_peak && cov >= 0.5 * static_cast<int>(rv.size()) &&
          (rmean - gmean) >= 0.3 * rmean) {
        fit = fit_white;
        used_white = true;
      }
    }
    if (!used_white) {
      fit = fitRingResp(rresp, prm);
    }
  }
  const cv::Mat & rmap = used_white ? rwhite : rresp;

  // 实拍连续亮环：bloom 会把灯环外缘外扩约 10%，fitRingResp 拟合到的是 Bloom 外缘。
  // 必须在采样灯环/内区/数字之前就把网格收回到真实灯环，否则远帧/小板的数字与内区
  // 全落在 Bloom 上（interior_median 接近 ring_peak、digit 相关下降，被验收条件误杀）。
  // 仿真白点路径由单应拟合，不做该修正。
  if (!used_white) {
    double u0 = 0.0, v0 = 0.0;
    fitPoint(fit, 0.0, 0.0, u0, v0);
    const double cx = prm.resp_scale_corr_x, cy = prm.resp_scale_corr_y;
    for (int c = 0; c < 3; ++c) {
      fit.h[0 * 3 + c] = cx * fit.h[0 * 3 + c] + (1.0 - cx) * u0 * fit.h[2 * 3 + c];
      fit.h[1 * 3 + c] = cy * fit.h[1 * 3 + c] + (1.0 - cy) * v0 * fit.h[2 * 3 + c];
    }
    fit.sx *= cx;
    fit.sy *= cy;
    fit.dx = u0 - 0.5 * (kCanonW - 1);
    fit.dy = v0 - 0.5 * (kCanonH - 1);
  }

  // 灯环采样统计
  std::vector<float> ring_vals, gap_vals;
  const int gap_rad = used_white ? 0 : prm.cell_radius;
  sampleCells(rmap, ringLeds(), fit, prm.cell_radius, ring_vals);
  sampleCells(rmap, ringGaps(), fit, gap_rad, gap_vals);
  const double ring_peak = percentile(ring_vals, 0.75);
  const double ring_mean = meanOf(ring_vals);
  const double gap_mean = meanOf(gap_vals);
  std::vector<float> out_vals;
  sampleCells(rmap, ringOutside(prm.outside_margin_mm), fit, prm.cell_radius, out_vals);
  const double outside_mean = meanOf(out_vals);
  int ring_covered = 0;
  for (float v : ring_vals) {
    if (v > 0.35 * ring_peak) {
      ++ring_covered;
    }
  }
  const double ring_coverage = static_cast<double>(ring_covered) /
                               static_cast<double>(std::max<size_t>(1, ring_vals.size()));

  // 内区（数字 ROI：x ±32mm、z ±37mm；避开灯环 Bloom，同时容纳 1/3/4/7 数字）
  constexpr int kRoiN = 80;
  std::vector<float> roi;
  roi.reserve(kRoiN * kRoiN);
  for (int iy = 0; iy < kRoiN; ++iy) {
    const double z = 37.0 - 74.0 * static_cast<double>(iy) / static_cast<double>(kRoiN - 1);
    for (int ix = 0; ix < kRoiN; ++ix) {
      const double x = -32.0 + 64.0 * static_cast<double>(ix) / static_cast<double>(kRoiN - 1);
      double u = 0.0, v = 0.0;
      fitPoint(fit, x, z, u, v);
      const int ui = std::max(0, std::min(kCanonW - 1, static_cast<int>(std::lround(u))));
      const int vi = std::max(0, std::min(kCanonH - 1, static_cast<int>(std::lround(v))));
      roi.push_back(static_cast<float>(rmap.at<uchar>(vi, ui)));
    }
  }
  const double bright_thr = 0.5 * ring_peak;
  int n_bright = 0;
  for (float v : roi) {
    if (v > bright_thr) {
      ++n_bright;
    }
  }
  const double interior_bright = static_cast<double>(n_bright) / static_cast<double>(roi.size());
  const double interior_median = percentile(roi, 0.5);

  // 颜色：四边形内红/蓝响应均值
  const double red_mean = meanInQuad(red_map, quad);
  const double blue_mean = meanInQuad(blue_map, quad);
  int color = RED;
  if (blue_mean > red_mean * prm.min_color_ratio) {
    color = BLUE;
  } else if (red_mean > blue_mean * prm.min_color_ratio) {
    color = RED;
  } else {
    color = blue_mean > red_mean ? BLUE : RED;
  }

  // 数字识别
  const auto & patterns = digitPatterns();
  std::array<double, 4> dscore{{0, 0, 0, 0}};
  std::array<double, 4> dcov{{0, 0, 0, 0}};
  int best_d = 0;
  for (int d = 0; d < 4; ++d) {
    std::vector<float> onv, offv;
    sampleCells(rmap, patterns[static_cast<size_t>(d)].on, fit, prm.cell_radius, onv);
    sampleCells(rmap, patterns[static_cast<size_t>(d)].off, fit, prm.cell_radius, offv);
    const double on_mean = meanOf(onv);
    const double off_mean = meanOf(offv);
    dscore[static_cast<size_t>(d)] = on_mean - off_mean;
    int cov = 0;
    for (float v : onv) {
      if (v > 0.5 * ring_peak) {
        ++cov;
      }
    }
    dcov[static_cast<size_t>(d)] =
      static_cast<double>(cov) / static_cast<double>(std::max<size_t>(1, onv.size()));
    if (dscore[static_cast<size_t>(d)] > dscore[static_cast<size_t>(best_d)]) {
      best_d = d;
    }
  }
  double second = -1e18;
  for (int d = 0; d < 4; ++d) {
    if (d != best_d) {
      second = std::max(second, dscore[static_cast<size_t>(d)]);
    }
  }
  const double best_score = dscore[static_cast<size_t>(best_d)];
  const double margin = best_score - second;
  const double rp_safe = std::max(ring_peak, 1.0);
  const double sc_norm = best_score / rp_safe;
  const double mg_norm = margin / rp_safe;

  // 最终角点：把物理灯环外缘 (±56.2, ±49.8 mm) 经 (s,dx,dy) + H^-1 映射回原图
  cv::Mat Hinv;
  cv::invert(H, Hinv);
  RingFit corner_fit = fit;
  cv::Point2f corners[4];
  const double px[4] = {-rw * 0.5, rw * 0.5, rw * 0.5, -rw * 0.5};
  const double pz[4] = {rh * 0.5, rh * 0.5, -rh * 0.5, -rh * 0.5};
  bool corner_ok = true;
  for (int k = 0; k < 4; ++k) {
    double u = 0.0, v = 0.0;
    fitPoint(corner_fit, px[k], pz[k], u, v);
    const double w = Hinv.at<double>(2, 0) * u + Hinv.at<double>(2, 1) * v + Hinv.at<double>(2, 2);
    if (std::abs(w) < 1e-12) {
      corner_ok = false;
      break;
    }
    corners[k].x = static_cast<float>(
      (Hinv.at<double>(0, 0) * u + Hinv.at<double>(0, 1) * v + Hinv.at<double>(0, 2)) / w);
    corners[k].y = static_cast<float>(
      (Hinv.at<double>(1, 0) * u + Hinv.at<double>(1, 1) * v + Hinv.at<double>(1, 2)) / w);
  }
  if (corner_ok) {
    cv::Point2f reordered[4];
    orderQuad(corners, reordered);
    for (int k = 0; k < 4; ++k) {
      corners[k] = reordered[k];
    }
  } else {
    for (int k = 0; k < 4; ++k) {
      corners[k] = quad[k];
    }
  }

  // ---- 验收条件 ----
  // 数字不可辨时（实拍远帧/小板的 1/3/7 常混淆）降级为无编号，但检测仍保留；
  // 无编号必须满足更强的灯环证据，避免红桶/蓝贴纸等实心亮物混入。
  const bool digit_ok =
    sc_norm >= prm.min_digit_score && mg_norm >= prm.min_digit_margin &&
    dcov[static_cast<size_t>(best_d)] >= prm.min_digit_coverage;
  std::string number_out = kDigitNames[best_d];
  if (!digit_ok) {
    number_out.clear();
  }
  bool ok = true;
  if (ring_peak < prm.min_ring_peak) ok = false;
  if (ring_coverage < prm.min_ring_coverage) ok = false;
  if (used_white && (ring_mean - gap_mean) < 0.25 * ring_mean) ok = false;
  if (interior_bright > prm.max_interior_bright) ok = false;
  if (interior_bright < prm.min_interior_bright) ok = false;
  if (interior_median > prm.max_interior_median_ratio * ring_peak) ok = false;
  if (!digit_ok) {
    if (ring_peak < prm.no_number_min_ring_peak) ok = false;
    if (ring_coverage < prm.no_number_min_ring_coverage) ok = false;
  }
  if (corner_ok && !validQuad(corners, prm.min_side_px, prm.max_side_px, prm.min_aspect,
                              prm.max_aspect)) {
    ok = false;
  }

  // 填 debug
  NewArmorDetector::DebugDetection & d = out.dbg;
  d.accepted = ok;
  d.used_white_map = used_white;
  d.ring_scale = fit.sx;
  d.ring_scale_y = fit.sy;
  d.ring_dx = fit.dx;
  d.ring_dy = fit.dy;
  d.ring_peak = ring_peak;
  d.ring_mean = ring_mean;
  d.ring_gap = gap_mean;
  d.ring_coverage = ring_coverage;
  d.ring_outside = outside_mean;
  d.interior_bright = interior_bright;
  d.interior_median = interior_median;
  d.digit_score = sc_norm;
  d.digit_margin = mg_norm;
  d.digit_scores = dscore;
  d.digit_coverage = dcov;
  d.red_mean = red_mean;
  d.blue_mean = blue_mean;
  if (prm.keep_debug_images) {
    d.rectified = rmap.clone();
    d.rectified_white = rwhite.clone();
  }

  Armor & a = d.armor;
  a.is_new_armor = true;
  a.type = ArmorType::SMALL;
  a.color = color;
  a.number = number_out;
  a.confidence = static_cast<float>(clampD(0.65 * sc_norm + 0.35 * mg_norm, 0.0, 1.0));
  for (int k = 0; k < 4; ++k) {
    a.corners[k] = corners[k];
  }
  a.center = (corners[0] + corners[1] + corners[2] + corners[3]) * 0.25f;
  a.classfication_result = std::string("new ") + (color == RED ? "red" : "blue") + " " +
                            a.number;

  out.accepted = ok;
  out.confidence = a.confidence;
  return out;
}

}  // namespace

// ---------------------------------------------------------------------------
// NewArmorDetector
// ---------------------------------------------------------------------------
NewArmorDetector::NewArmorDetector(const Params & params) : params_(params) {}

NewArmorDetector::NewArmorDetector() : params_() {}

std::vector<Armor> NewArmorDetector::detect(const cv::Mat & bgr_in)
{
  debug_.clear();
  std::vector<Armor> armors;
  if (bgr_in.empty()) {
    return armors;
  }
  cv::Mat bgr;
  if (bgr_in.channels() == 1) {
    cv::cvtColor(bgr_in, bgr, cv::COLOR_GRAY2BGR);
  } else if (bgr_in.channels() == 4) {
    cv::cvtColor(bgr_in, bgr, cv::COLOR_BGRA2BGR);
  } else {
    bgr = bgr_in;
  }

  // 1. 颜色响应图 / 白点图（8U 饱和减法，SIMD 加速；4K 也只需几毫秒）
  std::vector<cv::Mat> ch;
  cv::split(bgr, ch);  // B, G, R
  const cv::Mat & b = ch[0];
  const cv::Mat & g = ch[1];
  const cv::Mat & r = ch[2];
  cv::Mat red_map, blue_map;
  cv::subtract(r, cv::max(g, b), red_map);
  cv::subtract(b, cv::max(r, g), blue_map);
  cv::Mat resp = cv::max(red_map, blue_map);
  cv::Mat white = cv::min(cv::min(b, g), r);

  // 2. 候选：双阈值（基础阈值 + 高阈值收缩 bloom 防止相邻板/背景粘连）+ 闭运算 + 外部轮廓
  double max_resp = 0.0;
  {
    double minv = 0.0;
    cv::minMaxLoc(resp, &minv, &max_resp);
  }
  // 暗场景/无 Bloom（如仿真 native 外观、远距离弱灯）：高亮像素极少时自动降低阈值并加大闭运算核。
  double eff_thres = params_.response_thres;
  int eff_close = params_.close_ksize;
  {
    cv::Mat dump;
    cv::threshold(resp, dump, params_.response_thres, 255.0, cv::THRESH_BINARY);
    const double cnt = static_cast<double>(cv::countNonZero(dump));
    if (cnt > 30.0 && cnt < 0.001 * static_cast<double>(resp.total())) {
      eff_thres = std::min(eff_thres, 12.0);
      eff_close = std::max(eff_close, 11);
    }
  }
  std::vector<double> thresholds;
  thresholds.push_back(eff_thres);
  {
    const double high = std::max(eff_thres + 15.0, 0.55 * max_resp);
    if (high > eff_thres + 8.0 && high < 0.95 * max_resp) {
      thresholds.push_back(high);
    }
  }
  struct CoarseCand
  {
    cv::Point2f quad[4];
    double area = 0.0;
  };
  std::vector<CoarseCand> coarse_all;
  const cv::Mat close_kernel = eff_close > 1
    ? cv::getStructuringElement(
        cv::MORPH_ELLIPSE, cv::Size(eff_close, eff_close))
    : cv::Mat();
  for (double th : thresholds) {
    cv::Mat mask;
    cv::threshold(resp, mask, th, 255.0, cv::THRESH_BINARY);
    if (eff_close > 1) {
      cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, close_kernel);
    }
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    std::sort(contours.begin(), contours.end(), [](const auto & a, const auto & b) {
      return cv::contourArea(a) > cv::contourArea(b);
    });
    int taken = 0;
    for (const auto & cnt : contours) {
      if (taken >= params_.max_candidates) {
        break;
      }
      if (cv::contourArea(cnt) < params_.min_contour_area) {
        continue;
      }
      CoarseCand c;
      if (!coarseQuadFromContour(cnt, c.quad, c.area)) {
        continue;
      }
      coarse_all.push_back(c);
      ++taken;
    }
  }
  // 去重：同一块板在基础/高阈值下各有一个候选，保留更紧（面积更小）的那个；
  // 这样仿真里被 bloom 粘到相邻侧板的大轮廓会被高阈值下的单板轮廓替换。
  auto bboxXY = [](const cv::Point2f q[4], double & x0, double & y0, double & x1, double & y1) {
    x0 = y0 = 1e18;
    x1 = y1 = -1e18;
    for (int i = 0; i < 4; ++i) {
      x0 = std::min(x0, static_cast<double>(q[i].x));
      y0 = std::min(y0, static_cast<double>(q[i].y));
      x1 = std::max(x1, static_cast<double>(q[i].x));
      y1 = std::max(y1, static_cast<double>(q[i].y));
    }
  };
  auto bboxIoU = [&](const cv::Point2f a[4], const cv::Point2f b[4]) {
    double ax0, ay0, ax1, ay1, bx0, by0, bx1, by1;
    bboxXY(a, ax0, ay0, ax1, ay1);
    bboxXY(b, bx0, by0, bx1, by1);
    const double ix0 = std::max(ax0, bx0), iy0 = std::max(ay0, by0);
    const double ix1 = std::min(ax1, bx1), iy1 = std::min(ay1, by1);
    if (ix1 <= ix0 || iy1 <= iy0) return 0.0;
    const double inter = (ix1 - ix0) * (iy1 - iy0);
    const double ua = (ax1 - ax0) * (ay1 - ay0) + (bx1 - bx0) * (by1 - by0) - inter;
    return ua > 0 ? inter / ua : 0.0;
  };
  std::sort(coarse_all.begin(), coarse_all.end(), [](const CoarseCand & a, const CoarseCand & b) {
    return a.area < b.area;
  });
  std::vector<CoarseCand> coarse;
  for (const auto & c : coarse_all) {
    if (static_cast<int>(coarse.size()) >= params_.max_candidates) {
      break;
    }
    bool dup = false;
    for (const auto & k : coarse) {
      if (bboxIoU(c.quad, k.quad) > 0.45) {
        dup = true;
        break;
      }
      const cv::Point2f d =
        (c.quad[0] + c.quad[1] + c.quad[2] + c.quad[3]) * 0.25f -
        (k.quad[0] + k.quad[1] + k.quad[2] + k.quad[3]) * 0.25f;
      if (std::hypot(d.x, d.y) < 6.0) {
        dup = true;
        break;
      }
    }
    if (!dup) {
      coarse.push_back(c);
    }
  }

  // 3. 精修 + 评估
  std::vector<CandidateEval> accepted;
  for (const auto & c : coarse) {
    cv::Point2f refined[4];
    if (!refineQuad(resp, c.quad, params_, refined)) {
      for (int k = 0; k < 4; ++k) {
        refined[k] = c.quad[k];
      }
    }
    // 粗四边形几何预筛
    if (!validQuad(refined, params_.min_side_px * 0.8, params_.max_side_px, 0.2, 4.0)) {
      continue;
    }
    CandidateEval ev = evaluateCandidate(resp, white, red_map, blue_map, refined, params_);
    if (ev.accepted) {
      accepted.push_back(ev);
    } else {
      debug_.push_back(ev.dbg);
    }
  }

  // 4. 非极大值抑制（按置信度）
  std::sort(accepted.begin(), accepted.end(), [](const CandidateEval & a, const CandidateEval & b) {
    return a.confidence > b.confidence;
  });
  struct RectF
  {
    double x0, y0, x1, y1;
  };
  auto bboxOf = [](const cv::Point2f q[4]) {
    RectF r{q[0].x, q[0].y, q[0].x, q[0].y};
    for (int i = 1; i < 4; ++i) {
      r.x0 = std::min(r.x0, static_cast<double>(q[i].x));
      r.y0 = std::min(r.y0, static_cast<double>(q[i].y));
      r.x1 = std::max(r.x1, static_cast<double>(q[i].x));
      r.y1 = std::max(r.y1, static_cast<double>(q[i].y));
    }
    return r;
  };
  auto iou = [](const RectF & a, const RectF & b) {
    const double ix0 = std::max(a.x0, b.x0), iy0 = std::max(a.y0, b.y0);
    const double ix1 = std::min(a.x1, b.x1), iy1 = std::min(a.y1, b.y1);
    if (ix1 <= ix0 || iy1 <= iy0) return 0.0;
    const double inter = (ix1 - ix0) * (iy1 - iy0);
    const double ua = (a.x1 - a.x0) * (a.y1 - a.y0) + (b.x1 - b.x0) * (b.y1 - b.y0) - inter;
    return ua > 0 ? inter / ua : 0.0;
  };
  std::vector<bool> keep(accepted.size(), true);
  for (size_t i = 0; i < accepted.size(); ++i) {
    if (!keep[i]) continue;
    const RectF ri = bboxOf(accepted[i].dbg.armor.corners);
    for (size_t j = i + 1; j < accepted.size(); ++j) {
      if (!keep[j]) continue;
      const RectF rj = bboxOf(accepted[j].dbg.armor.corners);
      if (iou(ri, rj) > 0.35) {
        keep[j] = false;
        continue;
      }
      const cv::Point2f d = accepted[i].dbg.armor.center - accepted[j].dbg.armor.center;
      const double dist = std::hypot(d.x, d.y);
      const double min_side = std::min(
        std::min(ri.x1 - ri.x0, ri.y1 - ri.y0), std::min(rj.x1 - rj.x0, rj.y1 - rj.y0));
      if (dist < 0.35 * min_side) {
        keep[j] = false;
      }
    }
  }
  for (size_t i = 0; i < accepted.size(); ++i) {
    if (!keep[i]) continue;
    debug_.push_back(accepted[i].dbg);
    armors.push_back(accepted[i].dbg.armor);
  }
  return armors;
}

void NewArmorDetector::drawResults(cv::Mat & img) const
{
  if (img.empty() || img.channels() != 3) {
    return;
  }
  const double k = std::max(1.0, static_cast<double>(img.rows) / 1024.0);
  const int thickness = std::max(2, static_cast<int>(std::lround(1.5 * k)));
  const int dot_r = std::max(4, static_cast<int>(std::lround(3.0 * k)));
  for (const auto & d : debug_) {
    const Armor & a = d.armor;
    if (!a.is_new_armor || !d.accepted) continue;
    std::vector<cv::Point> poly;
    for (int i = 0; i < 4; ++i) {
      poly.emplace_back(
        static_cast<int>(std::lround(a.corners[i].x)),
        static_cast<int>(std::lround(a.corners[i].y)));
    }
    cv::polylines(img, poly, true, cv::Scalar(0, 255, 0), thickness, cv::LINE_AA);
    // 左上角黄色实心点，其余三角白色实心点
    cv::circle(img, poly[0], dot_r, cv::Scalar(0, 255, 255), cv::FILLED, cv::LINE_AA);
    cv::circle(img, poly[0], dot_r, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
    for (int i = 1; i < 4; ++i) {
      cv::circle(img, poly[i], dot_r, cv::Scalar(255, 255, 255), cv::FILLED, cv::LINE_AA);
      cv::circle(img, poly[i], dot_r, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
    }
    // 标签 “红 1 号 / 蓝 7 号”
    const double scale = std::max(0.7, 20.0 * k / new_armor_glyphs::kGlyphHeight) *
                         params_.label_scale;
    const int gap = static_cast<int>(std::lround(5.0 * scale));
    const int gh = static_cast<int>(std::lround(new_armor_glyphs::kGlyphHeight * scale));
    int text_w = gap;
    {
      using namespace new_armor_glyphs;
      const GlyphRef cg = a.color == RED ? GlyphRef{kRed, kRedWidth} : GlyphRef{kBlue, kBlueWidth};
      const GlyphRef ng = digitGlyph(a.number);
      text_w = static_cast<int>(std::lround((cg.w + (ng.w ? ng.w : 10) + kHaoWidth) * scale)) +
               3 * gap;
    }
    int tx = poly[0].x;
    int ty = poly[0].y - gh - 8;
    if (ty < 2) {
      ty = poly[3].y + 6;
    }
    tx = std::max(2, std::min(tx, img.cols - text_w - 2));
    ty = std::max(2, std::min(ty, img.rows - gh - 2));
    drawLabel(img, tx, ty, a.color, a.number, scale, cv::Scalar(255, 255, 255),
              cv::Scalar(0, 0, 0));
  }
}

}  // namespace rm_auto_aim
