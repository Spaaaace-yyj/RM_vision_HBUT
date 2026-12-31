// 2027 新装甲板 C++ 自瞄视频演示（离线测评视频 -> 检测 -> PnP -> 跟踪 -> 弹道瞄准）
//
// 全 C++（OpenCV + armor_detector 的 NewArmorDetector / PnPSolver），不依赖 Python。
// 输入：/home/twy/下载/rm_pick_test.mp4（4K 实拍视频）
// 输出：标注视频（检测绿框 + 跟踪锁定 + 预测提前点 + 虚拟准星 + 模拟云台视角 + HUD）
//       + 逐帧 JSON（检测/跟踪/瞄准状态）
//
// 说明：
//  - 视频没有真实云台/相机内参，默认按 4K 近似针孔（fx=fy=0.6*W=2304，cx=W/2，cy=H/2）
//    做 PnP；距离/角度为近似值，可用 --fx/--fy/--cx/--cy 传入实际标定。
//  - “虚拟云台”按 --gimbal-rate-deg 限速追踪瞄准角，准星收敛到预测瞄准点，
//    误差 < --fire-deg 时点亮 FIRE；右下角是跟随云台指向的模拟云台视角。
//  - 未修改 tracker/controller；这是离线自瞄效果演示。ROS 在线管线仍用 bringup launch。
//
// 用法：
//   new_armor_aim_video --input /home/twy/下载/rm_pick_test.mp4
//       --output /tmp/aim_720p.mp4 --json /tmp/aim.json --out-width 1280 --stride 2

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "armor_detector/new_armor_detector.hpp"
#include "armor_detector/pnp_solver.hpp"

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kG = 9.81;

double deg(double rad) { return rad * 180.0 / kPi; }
double rad(double d) { return d * kPi / 180.0; }

struct Options
{
  std::string input = "/home/twy/下载/rm_pick_test.mp4";
  std::string output = "/tmp/rm_aim_720p.mp4";
  std::string json;
  int out_width = 1280;
  int stride = 2;
  int max_frames = 0;
  double start_s = 0.0;
  double end_s = -1.0;
  double fx = 0.0;
  double fy = 0.0;
  double cx = -1.0;
  double cy = -1.0;
  std::string color = "red";
  double bullet_speed = 25.0;
  double latency = 0.04;
  double gimbal_rate_deg = 90.0;
  double fire_deg = 0.6;
  double lead_gain = 1.0;
  bool gimbal_view = true;
  bool quiet = false;
};

struct TrackState
{
  bool has_target = false;
  bool tracking = false;
  int lost = 0;
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Vector3d v = Eigen::Vector3d::Zero();
  double last_t = 0.0;
  int id_color = 0;
  std::string number;
  double last_detect_ms = 0.0;
  double last_err_deg = 0.0;
  cv::Point2f last_px = cv::Point2f(0, 0);
  std::map<std::string, int> number_votes;

  std::string stableNumber() const {
    std::string best;
    int bc = 0;
    for (const auto & kv : number_votes) {
      if (kv.second > bc) { bc = kv.second; best = kv.first; }
    }
    return best;
  }
};

struct AimOut
{
  bool has = false;
  bool fire = false;
  Eigen::Vector3d p_meas = Eigen::Vector3d::Zero();
  Eigen::Vector3d p_aim = Eigen::Vector3d::Zero();
  cv::Point2f center_px = cv::Point2f(0, 0);
  cv::Point2f aim_px = cv::Point2f(0, 0);
  cv::Point2f reticle_px = cv::Point2f(0, 0);
  double dist = 0.0;
  double yaw_cmd = 0.0;
  double pitch_cmd = 0.0;
  double yaw_cur = 0.0;
  double pitch_cur = 0.0;
  double err_deg = 0.0;
  double lead_s = 0.0;
  double drop_m = 0.0;
  int color = 0;
  std::string number;
  double confidence = 0.0;
  int armor_index = -1;
};

void printUsage(const char * argv0)
{
  std::printf(
    "Usage: %s --input <video> --output <mp4> [options]\n"
    "  --json <path>            per-frame aim/track JSON\n"
    "  --out-width <px>         output width (default 1280)\n"
    "  --stride <n>             process every n-th frame (default 2)\n"
    "  --max-frames <n>         stop after n processed frames (0=all)\n"
    "  --start <s> --end <s>    time range in source seconds (default 0..EOF)\n"
    "  --fx/--fy/--cx/--cy      camera intrinsics (default: 0.6*W, W/2, H/2)\n"
    "  --color red|blue|any     target team colour (default red)\n"
    "  --bullet-speed <m/s>     default 25\n"
    "  --latency <s>            assumed image/control latency (default 0.04)\n"
    "  --gimbal-rate-deg <d/s>  simulated gimbal slew rate (default 180)\n"
    "  --fire-deg <deg>         FIRE when |yaw err| and |pitch err| < this (default 0.6)\n"
    "  --lead-gain <x>          lead gain multiplier (default 1.0)\n"
    "  --no-gimbal-view         disable bottom-right simulated gimbal inset\n"
    "  --quiet\n",
    argv0);
}

bool parseArgs(int argc, char ** argv, Options & opt)
{
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&](std::string & out) -> bool {
        if (i + 1 >= argc) { return false; }
        out = argv[++i];
        return true;
      };
    auto nextDouble = [&](double & out) -> bool {
        std::string s;
        if (!next(s)) { return false; }
        out = std::atof(s.c_str());
        return true;
      };
    auto nextInt = [&](int & out) -> bool {
        std::string s;
        if (!next(s)) { return false; }
        out = std::atoi(s.c_str());
        return true;
      };
    if (a == "--input") { if (!next(opt.input)) return false; }
    else if (a == "--output") { if (!next(opt.output)) return false; }
    else if (a == "--json") { if (!next(opt.json)) return false; }
    else if (a == "--out-width") { if (!nextInt(opt.out_width)) return false; }
    else if (a == "--stride") { if (!nextInt(opt.stride)) return false; }
    else if (a == "--max-frames") { if (!nextInt(opt.max_frames)) return false; }
    else if (a == "--start") { if (!nextDouble(opt.start_s)) return false; }
    else if (a == "--end") { if (!nextDouble(opt.end_s)) return false; }
    else if (a == "--fx") { if (!nextDouble(opt.fx)) return false; }
    else if (a == "--fy") { if (!nextDouble(opt.fy)) return false; }
    else if (a == "--cx") { if (!nextDouble(opt.cx)) return false; }
    else if (a == "--cy") { if (!nextDouble(opt.cy)) return false; }
    else if (a == "--color") { if (!next(opt.color)) return false; }
    else if (a == "--bullet-speed") { if (!nextDouble(opt.bullet_speed)) return false; }
    else if (a == "--latency") { if (!nextDouble(opt.latency)) return false; }
    else if (a == "--gimbal-rate-deg") { if (!nextDouble(opt.gimbal_rate_deg)) return false; }
    else if (a == "--fire-deg") { if (!nextDouble(opt.fire_deg)) return false; }
    else if (a == "--lead-gain") { if (!nextDouble(opt.lead_gain)) return false; }
    else if (a == "--no-gimbal-view") { opt.gimbal_view = false; }
    else if (a == "--quiet") { opt.quiet = true; }
    else if (a == "--help" || a == "-h") { printUsage(argv[0]); return false; }
    else { std::fprintf(stderr, "unknown arg: %s\n", a.c_str()); printUsage(argv[0]); return false; }
  }
  return true;
}

cv::Matx33d makeK(int W, int H, const Options & opt)
{
  double fx = opt.fx > 0 ? opt.fx : 0.6 * static_cast<double>(W);
  double fy = opt.fy > 0 ? opt.fy : fx;
  double cx = opt.cx > 0 ? opt.cx : 0.5 * static_cast<double>(W);
  double cy = opt.cy > 0 ? opt.cy : 0.5 * static_cast<double>(H);
  return cv::Matx33d(fx, 0, cx, 0, fy, cy, 0, 0, 1);
}

cv::Point2f project(const cv::Matx33d & K, const Eigen::Vector3d & p)
{
  if (p.z() < 1e-4) {
    return cv::Point2f(-100000, -100000);
  }
  const double u = K(0, 0) * p.x() / p.z() + K(0, 2);
  const double v = K(1, 1) * p.y() / p.z() + K(1, 2);
  return cv::Point2f(static_cast<float>(u), static_cast<float>(v));
}

void drawCross(cv::Mat & img, const cv::Point2f & p, const cv::Scalar & col, int r, int thick)
{
  cv::circle(img, p, r, col, thick, cv::LINE_AA);
  cv::line(img, cv::Point(static_cast<int>(p.x) - r - 4, static_cast<int>(p.y)),
           cv::Point(static_cast<int>(p.x) + r + 4, static_cast<int>(p.y)), col, thick, cv::LINE_AA);
  cv::line(img, cv::Point(static_cast<int>(p.x), static_cast<int>(p.y) - r - 4),
           cv::Point(static_cast<int>(p.x), static_cast<int>(p.y) + r + 4), col, thick, cv::LINE_AA);
}



}  // namespace

int main(int argc, char ** argv)
{
  Options opt;
  if (!parseArgs(argc, argv, opt)) {
    return 1;
  }
  cv::VideoCapture cap(opt.input);
  if (!cap.isOpened()) {
    std::fprintf(stderr, "failed to open input: %s\n", opt.input.c_str());
    return 2;
  }
  const int W = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_WIDTH));
  const int H = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_HEIGHT));
  const double src_fps = cap.get(cv::CAP_PROP_FPS) > 1.0 ? cap.get(cv::CAP_PROP_FPS) : 60.0;
  const int total = static_cast<int>(cap.get(cv::CAP_PROP_FRAME_COUNT));
  const int stride = std::max(1, opt.stride);
  const int out_w = opt.out_width;
  const int out_h = static_cast<int>(std::lround(static_cast<double>(out_w) * H / std::max(1, W)));
  const double out_scale = static_cast<double>(out_w) / static_cast<double>(W);
  const double fps_out = src_fps / static_cast<double>(stride);
  const cv::Matx33d K4 = makeK(W, H, opt);
  cv::Matx33d Kout = K4;
  Kout(0, 0) *= out_scale;
  Kout(1, 1) *= out_scale;
  Kout(0, 2) *= out_scale;
  Kout(1, 2) *= out_scale;

  // PnP solver（离线无 TF，PnPSolver 内部自动回退相机系）
  const std::array<double, 9> Karr = {{
    K4(0, 0), K4(0, 1), K4(0, 2),
    K4(1, 0), K4(1, 1), K4(1, 2),
    K4(2, 0), K4(2, 1), K4(2, 2)}};
  const std::vector<double> dist = {0, 0, 0, 0, 0};
  rm_auto_aim::PnPSolver pnp(Karr, dist, nullptr, 112.4, 99.6);

  rm_auto_aim::NewArmorDetector detector;
  cv::VideoWriter writer;
  if (!opt.output.empty()) {
    const cv::Size osz(out_w, out_h);
    const int fourcc = cv::VideoWriter::fourcc('m', 'p', '4', 'v');
    writer.open(opt.output, fourcc, fps_out, osz, true);
    if (!writer.isOpened()) {
      std::fprintf(stderr, "failed to open output: %s\n", opt.output.c_str());
      return 3;
    }
  }
  std::ofstream jf;
  if (!opt.json.empty()) {
    jf.open(opt.json);
    jf << "{\n  \"input\": \"" << opt.input << "\",\n  \"width\": " << W
       << ", \"height\": " << H << ", \"fps\": " << src_fps << ", \"stride\": " << stride
       << ",\n  \"camera\": {\"fx\": " << K4(0, 0) << ", \"fy\": " << K4(1, 1)
       << ", \"cx\": " << K4(0, 2) << ", \"cy\": " << K4(1, 2) << "},\n  \"frames\": [\n";
  }

  const rclcpp::Time t_zero(0, 0, RCL_ROS_TIME);
  TrackState tr;
  double gimbal_yaw = 0.0;
  double gimbal_pitch = 0.0;
  const bool want_red = (opt.color != "blue");
  const bool want_blue = (opt.color != "red");
  int processed = 0;
  int det_total = 0;
  int fire_frames = 0;
  int track_frames = 0;
  double detect_ms_sum = 0.0;
  const auto wall_start = std::chrono::steady_clock::now();
  double video_t = 0.0;

  int start_idx = static_cast<int>(std::floor(std::max(0.0, opt.start_s) * src_fps));
  start_idx = (start_idx / stride) * stride;
  int end_idx = total;
  if (opt.end_s > 0.0) {
    end_idx = std::min(total, static_cast<int>(std::ceil(opt.end_s * src_fps)));
  }
  for (int fidx = start_idx; fidx < end_idx; fidx += stride) {
    if (opt.max_frames > 0 && processed >= opt.max_frames) { break; }
    if (!cap.grab()) { break; }
    cv::Mat frame;
    if (!cap.retrieve(frame) || frame.empty()) { break; }
    video_t = static_cast<double>(fidx) / src_fps;
    const double dt_frame = static_cast<double>(stride) / src_fps;

    const auto t0 = std::chrono::steady_clock::now();
    std::vector<rm_auto_aim::Armor> armors = detector.detect(frame);
    const double det_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    detect_ms_sum += det_ms;
    det_total += static_cast<int>(armors.size());

    // ---- PnP for every detection（取出 3D 测量）----
    struct Cand
    {
      Eigen::Vector3d p;
      cv::Point2f px;
      int idx;
      double area;
      double conf;
      int color;
      std::string number;
    };
    std::vector<Cand> cands;
    for (size_t i = 0; i < armors.size(); ++i) {
      rm_auto_aim::Armor & a = armors[i];
      if (a.is_new_armor == false) { continue; }
      if (a.color == rm_auto_aim::RED && !want_red) { continue; }
      if (a.color == rm_auto_aim::BLUE && !want_blue) { continue; }
      cv::Mat rvec, tvec;
      bool ok = pnp.solvePnP(a, rvec, tvec, t_zero);
      if (!ok || tvec.rows < 3) { continue; }
      Eigen::Vector3d p(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
      if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z()) ||
          p.z() < 0.2 || p.z() > 30.0) {
        continue;
      }
      Cand c;
      c.p = p;
      c.px = a.center;
      c.idx = static_cast<int>(i);
      c.area = static_cast<double>(cv::contourArea(std::vector<cv::Point2f>(a.corners, a.corners + 4)));
      c.conf = a.confidence;
      c.color = a.color;
      c.number = a.number;
      cands.push_back(c);
    }

    // ---- 跟踪：预测 -> 最近邻 -> alpha-beta ----
    int match_ci = -1;
    if (tr.has_target && tr.tracking) {
      Eigen::Vector3d p_pred = tr.p + tr.v * dt_frame;
      double best = 1e9;
      for (size_t ci = 0; ci < cands.size(); ++ci) {
        const double d3 = (cands[ci].p - p_pred).norm();
        const double dpx = cv::norm(cands[ci].px - tr.last_px);
        if (d3 < best && d3 < 1.2 && dpx < 160.0) {
          best = d3;
          match_ci = static_cast<int>(ci);
        }
      }
    } else {
      double best = -1e9;
      for (size_t ci = 0; ci < cands.size(); ++ci) {
        // 初锁：面积大、置信度高、靠近画面中心优先
        const double score = cands[ci].area * 0.02 + cands[ci].conf * 10.0 -
                             0.02 * cv::norm(cands[ci].px - cv::Point2f(W * 0.5f, H * 0.5f));
        if (score > best) {
          best = score;
          match_ci = static_cast<int>(ci);
        }
      }
    }

    AimOut aim;
    aim.yaw_cur = gimbal_yaw;
    aim.pitch_cur = gimbal_pitch;
    if (match_ci >= 0) {
      const Cand & c = cands[static_cast<size_t>(match_ci)];
      if (!tr.has_target || !tr.tracking) {
        tr.has_target = true;
        tr.tracking = true;
        tr.p = c.p;
        tr.v.setZero();
        tr.last_t = video_t;
        tr.id_color = c.color;
        tr.number = c.number;
        tr.number_votes.clear();
        if (!c.number.empty()) { tr.number_votes[c.number] = 1; }
      } else {
        const double dt = std::max(1e-3, video_t - tr.last_t);
        const Eigen::Vector3d p_pred = tr.p + tr.v * dt;
        const Eigen::Vector3d resid = c.p - p_pred;
        const double alpha = 0.60;
        const double beta = 0.18;
        tr.p = p_pred + alpha * resid;
        tr.v = tr.v + (beta / dt) * resid;
        const double vmax = 8.0;
        if (tr.v.norm() > vmax) { tr.v *= vmax / tr.v.norm(); }
        tr.last_t = video_t;
        tr.number = c.number;
        tr.id_color = c.color;
        if (!c.number.empty()) { tr.number_votes[c.number] += 1; }
      }
      tr.lost = 0;
      tr.last_detect_ms = det_ms;
      tr.last_px = c.px;

      // 预测/提前量 + 弹道下坠
      const double dist = tr.p.norm();
      const double t_flight = dist / std::max(opt.bullet_speed, 5.0);
      const double lead_s = opt.lead_gain * t_flight + opt.latency;
      const Eigen::Vector3d p_aim0 = tr.p + tr.v * lead_s;
      const double drop = 0.5 * kG * t_flight * t_flight;
      // 相机光学系 x 右、y 下、z 前；抬枪补偿 => y 减小
      const Eigen::Vector3d p_aim(p_aim0.x(), p_aim0.y() - drop, p_aim0.z());
      const double yaw_cmd = std::atan2(p_aim.x(), p_aim.z());
      const double pitch_cmd = std::atan2(-p_aim.y(), std::sqrt(p_aim.x() * p_aim.x() + p_aim.z() * p_aim.z()));

      // 模拟云台限速追踪
      const double max_step = rad(opt.gimbal_rate_deg) * dt_frame;
      const double dyaw = std::max(-max_step, std::min(max_step, yaw_cmd - gimbal_yaw));
      const double dpitch = std::max(-max_step, std::min(max_step, pitch_cmd - gimbal_pitch));
      gimbal_yaw += dyaw;
      gimbal_pitch += dpitch;
      const double err_yaw = yaw_cmd - gimbal_yaw;
      const double err_pitch = pitch_cmd - gimbal_pitch;
      const double err = std::sqrt(err_yaw * err_yaw + err_pitch * err_pitch);
      const bool fire = (err < rad(opt.fire_deg)) && tr.lost == 0;
      if (fire) { ++fire_frames; }
      ++track_frames;
      tr.last_err_deg = deg(err);

      aim.has = true;
      aim.fire = fire;
      aim.p_meas = c.p;
      aim.p_aim = p_aim;
      aim.center_px = c.px;
      aim.aim_px = project(K4, p_aim);
      aim.dist = dist;
      aim.yaw_cmd = yaw_cmd;
      aim.pitch_cmd = pitch_cmd;
      aim.yaw_cur = gimbal_yaw;
      aim.pitch_cur = gimbal_pitch;
      aim.err_deg = deg(err);
      aim.lead_s = lead_s;
      aim.drop_m = drop;
      aim.color = c.color;
      aim.number = c.number;
      aim.confidence = c.conf;
      aim.armor_index = c.idx;
    } else {
      if (tr.has_target) {
        ++tr.lost;
        tr.last_t = video_t;
        // 丢检时按速度外推，短时间保持跟踪（类似 tracker 的短暂预测）
        tr.p = tr.p + tr.v * dt_frame;
        if (tr.lost > 15) {
          tr.tracking = false;
          tr.has_target = false;
          tr.v.setZero();
        }
      }
      aim.has = false;
      aim.yaw_cur = gimbal_yaw;
      aim.pitch_cur = gimbal_pitch;
    }

    // 虚拟准星投影像素
    const Eigen::Vector3d gdir(
      std::sin(gimbal_yaw) * std::cos(gimbal_pitch),
      -std::sin(gimbal_pitch),
      std::cos(gimbal_yaw) * std::cos(gimbal_pitch));
    cv::Point2f reticle4 = project(K4, gdir);
    aim.reticle_px = cv::Point2f(static_cast<float>(reticle4.x * out_scale),
                                 static_cast<float>(reticle4.y * out_scale));

    // ---- 绘制（全部在 C++ 完成：绿框/黄白点 + 跟踪高亮 + 预测提前点 + 准星 + 模拟云台视角） ----
    cv::Mat vis;
    cv::resize(frame, vis, cv::Size(out_w, out_h), 0, 0, cv::INTER_AREA);

    // 所有检测：绿框 + 左上黄点/其余白点（不画易混淆的逐板编号标签）
    for (size_t ai = 0; ai < armors.size(); ++ai) {
      const rm_auto_aim::Armor & a = armors[ai];
      if (!a.is_new_armor) { continue; }
      std::vector<cv::Point> poly;
      for (int k = 0; k < 4; ++k) {
        poly.emplace_back(static_cast<int>(std::lround(a.corners[k].x * out_scale)),
                          static_cast<int>(std::lround(a.corners[k].y * out_scale)));
      }
      const bool is_tracked = (aim.has && static_cast<int>(ai) == aim.armor_index);
      cv::polylines(vis, poly, true, is_tracked ? cv::Scalar(255, 255, 0) : cv::Scalar(0, 255, 0),
                    is_tracked ? 3 : 2, cv::LINE_AA);
      if (!is_tracked) {
        cv::circle(vis, poly[0], 4, cv::Scalar(0, 255, 255), cv::FILLED, cv::LINE_AA);
        for (int k = 1; k < 4; ++k) {
          cv::circle(vis, poly[k], 3, cv::Scalar(255, 255, 255), cv::FILLED, cv::LINE_AA);
        }
      }
    }

    // 跟踪目标高亮（青色粗框 + 稳定编号标签）
    if (aim.has && aim.armor_index >= 0 && aim.armor_index < static_cast<int>(armors.size())) {
      // 注意：目标编号/身份显示在顶部 HUD（稳定多数投票），不在框上贴字，避免与准星/实际数字重叠。
      // 3D 速度箭头投影
      const cv::Point2f p0 = project(Kout, tr.p);
      const cv::Point2f p1 = project(Kout, tr.p + tr.v * 0.25);
      if (p0.x > -5000 && p1.x > -5000) {
        cv::arrowedLine(vis, p0, p1, cv::Scalar(255, 200, 0), 2, cv::LINE_AA, 0, 0.25);
      }
      const cv::Point2f aim_px_out(aim.aim_px.x * static_cast<float>(out_scale),
                                   aim.aim_px.y * static_cast<float>(out_scale));
      if (aim_px_out.x > -5000 && aim_px_out.y > -5000) {
        // 预测提前点（黄十字）
        drawCross(vis, aim_px_out, cv::Scalar(0, 255, 255), 7, 2);
      }
      // 虚拟准星：圆环 + 四向刻度（FIRE 时绿色加粗）
      const cv::Scalar ret_col = aim.fire ? cv::Scalar(0, 255, 60) : cv::Scalar(255, 255, 0);
      const int rr = aim.fire ? 18 : 14;
      const int rt = aim.fire ? 3 : 2;
      cv::circle(vis, aim.reticle_px, rr, ret_col, rt, cv::LINE_AA);
      cv::line(vis, cv::Point(static_cast<int>(aim.reticle_px.x) - rr - 7, static_cast<int>(aim.reticle_px.y)),
               cv::Point(static_cast<int>(aim.reticle_px.x) - rr + 4, static_cast<int>(aim.reticle_px.y)), ret_col, rt, cv::LINE_AA);
      cv::line(vis, cv::Point(static_cast<int>(aim.reticle_px.x) + rr - 4, static_cast<int>(aim.reticle_px.y)),
               cv::Point(static_cast<int>(aim.reticle_px.x) + rr + 7, static_cast<int>(aim.reticle_px.y)), ret_col, rt, cv::LINE_AA);
      cv::line(vis, cv::Point(static_cast<int>(aim.reticle_px.x), static_cast<int>(aim.reticle_px.y) - rr - 7),
               cv::Point(static_cast<int>(aim.reticle_px.x), static_cast<int>(aim.reticle_px.y) - rr + 4), ret_col, rt, cv::LINE_AA);
      cv::line(vis, cv::Point(static_cast<int>(aim.reticle_px.x), static_cast<int>(aim.reticle_px.y) + rr - 4),
               cv::Point(static_cast<int>(aim.reticle_px.x), static_cast<int>(aim.reticle_px.y) + rr + 7), ret_col, rt, cv::LINE_AA);
    } else {
      cv::circle(vis, aim.reticle_px, 16, cv::Scalar(180, 180, 180), 1, cv::LINE_AA);
      drawCross(vis, aim.reticle_px, cv::Scalar(180, 180, 180), 0, 1);
      cv::putText(vis, "SEARCHING...", cv::Point(out_w / 2 - 90, 92),
                  cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 200, 255), 2, cv::LINE_AA);
    }

    // ---- HUD ----
    cv::rectangle(vis, cv::Point(0, 0), cv::Point(out_w, 62), cv::Scalar(12, 12, 12), cv::FILLED);
    cv::line(vis, cv::Point(0, 62), cv::Point(out_w, 62), cv::Scalar(0, 180, 120), 2);
    std::ostringstream hud1;
    const char * state = (tr.has_target && tr.tracking) ? (tr.lost > 0 ? "HOLD" : "TRACKING") : "SEARCHING";
    hud1 << "C++ AUTO AIM (offline video)  |  STATE: " << state
         << "  |  target: " << (aim.has ? (aim.color == rm_auto_aim::RED ? "RED " : "BLUE ") : "-")
         << (aim.has ? (tr.stableNumber().empty() ? "?" : tr.stableNumber()) : "")
         << "  |  dist: " << std::fixed << std::setprecision(2) << (aim.has ? aim.dist : 0.0) << " m"
         << "  |  lead: " << std::setprecision(3) << (aim.has ? aim.lead_s : 0.0) << " s"
         << "  |  det: " << std::setprecision(0) << det_ms << " ms";
    cv::putText(vis, hud1.str(), cv::Point(16, 27), cv::FONT_HERSHEY_SIMPLEX, 0.62,
                cv::Scalar(235, 255, 235), 1, cv::LINE_AA);
    std::ostringstream hud2;
    hud2 << "yaw cmd " << std::showpos << std::fixed << std::setprecision(1) << deg(aim.yaw_cmd)
         << " deg  pitch cmd " << deg(aim.pitch_cmd) << " deg  |  gimbal yaw " << deg(aim.yaw_cur)
         << " pitch " << deg(aim.pitch_cur) << "  |  err " << std::noshowpos << std::setprecision(2)
         << (aim.has ? aim.err_deg : 0.0) << " deg";
    cv::putText(vis, hud2.str(), cv::Point(16, 51), cv::FONT_HERSHEY_SIMPLEX, 0.55,
                (aim.fire ? cv::Scalar(0, 255, 80) : cv::Scalar(220, 220, 220)), 1, cv::LINE_AA);
    if (aim.fire) {
      cv::rectangle(vis, cv::Point(out_w - 118, 8), cv::Point(out_w - 14, 54),
                    cv::Scalar(0, 255, 60), cv::FILLED);
      cv::putText(vis, "FIRE", cv::Point(out_w - 104, 42), cv::FONT_HERSHEY_SIMPLEX, 0.9,
                  cv::Scalar(0, 0, 0), 2, cv::LINE_AA);
    }

    // ---- 模拟云台视角（右下角）：以虚拟准星为中心裁剪 + 中心十字 ----
    if (opt.gimbal_view) {
      const int iw = std::min(420, out_w / 2);
      const int ih = std::min(236, out_h / 2);
      int x0 = static_cast<int>(std::lround(aim.reticle_px.x)) - iw / 2;
      int y0 = static_cast<int>(std::lround(aim.reticle_px.y)) - ih / 2;
      x0 = std::max(0, std::min(out_w - iw, x0));
      y0 = std::max(0, std::min(out_h - ih, y0));
      if (x0 >= 0 && y0 >= 0 && x0 + iw <= out_w && y0 + ih <= out_h) {
        cv::Mat inset = vis(cv::Rect(x0, y0, iw, ih)).clone();
        cv::rectangle(inset, cv::Rect(0, 0, iw, ih), cv::Scalar(0, 255, 180), 2);
        drawCross(inset, cv::Point2f(iw * 0.5f, ih * 0.5f), cv::Scalar(0, 255, 0), 12, 2);
        cv::rectangle(inset, cv::Rect(0, 0, iw, 24), cv::Scalar(10, 10, 10), cv::FILLED);
        cv::putText(inset, "GIMBAL VIEW (simulated)", cv::Point(8, 17),
                    cv::FONT_HERSHEY_SIMPLEX, 0.48, cv::Scalar(0, 255, 180), 1, cv::LINE_AA);
        inset.copyTo(vis(cv::Rect(out_w - iw - 12, out_h - ih - 12, iw, ih)));
        cv::rectangle(vis, cv::Rect(out_w - iw - 12, out_h - ih - 12, iw, ih),
                      cv::Scalar(0, 255, 180), 2);
      }
    }

    if (writer.isOpened()) { writer.write(vis); }

    // ---- JSON ----
    if (jf.is_open()) {
      if (processed > 0) { jf << ",\n"; }
      jf << "  {\"frame\": " << fidx << ", \"t\": " << std::fixed << std::setprecision(4) << video_t
         << ", \"detect_ms\": " << std::setprecision(2) << det_ms
         << ", \"detections\": [";
      for (size_t di = 0; di < armors.size(); ++di) {
        const rm_auto_aim::Armor & a = armors[di];
        if (di) { jf << ", "; }
        jf << "{\"color\": \"" << (a.color == rm_auto_aim::RED ? "red" : "blue")
           << "\", \"number\": \"" << a.number << "\", \"confidence\": " << std::setprecision(3)
           << a.confidence << ", \"center\": [" << a.center.x << ", " << a.center.y << "]}";
      }
      jf << "], \"tracking\": " << (tr.tracking ? "true" : "false")
         << ", \"lost\": " << tr.lost;
      if (aim.has) {
        jf << ", \"target\": {\"color\": \"" << (aim.color == rm_auto_aim::RED ? "red" : "blue")
           << "\", \"number\": \"" << aim.number << "\", \"dist\": " << std::setprecision(3) << aim.dist
           << ", \"p\": [" << tr.p.x() << ", " << tr.p.y() << ", " << tr.p.z() << "]"
           << ", \"v\": [" << tr.v.x() << ", " << tr.v.y() << ", " << tr.v.z() << "]"
           << ", \"aim_px\": [" << aim.aim_px.x << ", " << aim.aim_px.y << "]"
           << ", \"yaw_cmd_deg\": " << deg(aim.yaw_cmd) << ", \"pitch_cmd_deg\": " << deg(aim.pitch_cmd)
           << ", \"gimbal_yaw_deg\": " << deg(aim.yaw_cur) << ", \"gimbal_pitch_deg\": " << deg(aim.pitch_cur)
           << ", \"err_deg\": " << aim.err_deg << ", \"lead_s\": " << aim.lead_s
           << ", \"drop_m\": " << aim.drop_m << ", \"fire\": " << (aim.fire ? "true" : "false") << "}";
      }
      jf << "}";
    }

    ++processed;
    if (!opt.quiet && (processed % 100 == 0 || processed == 1)) {
      std::printf("[%d/%d] frame %d  dets=%zu  state=%s  fire=%d  %.1f ms\n",
                  processed, (total + stride - 1) / stride, fidx, armors.size(),
                  (tr.tracking ? (tr.lost ? "HOLD" : "TRACK") : "SEARCH"),
                  aim.fire ? 1 : 0, det_ms);
      std::fflush(stdout);
    }
  }
  cap.release();
  if (writer.isOpened()) { writer.release(); }
  if (jf.is_open()) {
    jf << "\n  ],\n  \"summary\": {\"processed_frames\": " << processed
       << ", \"detections\": " << det_total << ", \"track_frames\": " << track_frames
       << ", \"fire_frames\": " << fire_frames
       << ", \"detect_ms_mean\": " << (processed ? detect_ms_sum / processed : 0.0) << "}\n}\n";
    jf.close();
  }
  const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_start).count();
  std::printf("done: processed=%d detections=%d track_frames=%d fire_frames=%d (%.1f%%) "
              "detect_mean=%.1f ms wall=%.1f s -> %s\n",
              processed, det_total, track_frames, fire_frames,
              processed ? 100.0 * fire_frames / processed : 0.0,
              processed ? detect_ms_sum / processed : 0.0, wall, opt.output.c_str());
  return 0;
}
