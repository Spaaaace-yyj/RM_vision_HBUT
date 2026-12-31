// 2027 新装甲板 C++ 检测器离线工具
//
// 直接用 C++ 版 NewArmorDetector 跑图片/图片目录/视频，输出：
//   - 标注图或标注视频（绿色四边形 + 左上黄点/其余白点 + “红 1 号”标签）
//   - 逐帧检测 JSON（角点、颜色、编号、置信度、灯环拟合调试量），供 Python 与 GT 对齐评测
//   - 汇总统计（检出帧数、平均耗时、颜色/编号分布）
//
// 用法示例：
//   new_armor_offline --input /tmp/na_frames/f_38.png --output /tmp/out.png
//   new_armor_offline --input /home/twy/下载/rm_pick_test.mp4 --output /tmp/annot.mp4
//       --json /tmp/dets.json --stride 2 --max-width 1920
//   new_armor_offline --input tools/new_armor/sim/data/minimal/n3_blue_2.8m/frames
//       --json /tmp/sim_dets.json --output /tmp/sim_annot --save-rectified /tmp/rect

#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <sys/stat.h>

#include "armor_detector/new_armor_detector.hpp"

namespace
{
bool isDirectory(const std::string & path)
{
  struct stat st;
  if (stat(path.c_str(), &st) != 0) return false;
  return S_ISDIR(st.st_mode);
}

bool endsWith(const std::string & s, const std::string & suffix)
{
  return s.size() >= suffix.size() &&
         s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}

std::string jsonEscape(const std::string & s)
{
  std::string out;
  for (char c : s) {
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if (c == '\n') {
      out += "\\n";
    } else {
      out += c;
    }
  }
  return out;
}

std::string fmt(double v, int prec = 3)
{
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(prec) << v;
  return ss.str();
}

void printUsage()
{
  std::cout
    << "Usage: new_armor_offline --input <video|image|dir> [options]\n"
    << "  --output <path>          annotated image / video / directory\n"
    << "  --json <path>            per-frame detections JSON\n"
    << "  --max-width <px>         downscale input for speed (default: keep)\n"
    << "  --stride <n>             process every n-th video frame (default 1)\n"
    << "  --max-frames <n>         stop after n processed frames\n"
    << "  --save-rectified <dir>   dump rectified canonical maps for debugging\n"
    << "  --label-scale <x>        label size multiplier (default 1.0)\n"
    << "  --response-thres <v>     color response threshold (default 50)\n"
    << "  --close-ksize <n>        morphology close kernel (default 7)\n"
    << "  --edge-frac <v>          edge = frac * local peak (default 0.5)\n"
    << "  --min-digit-score <v>    default 0.12\n"
    << "  --min-digit-margin <v>   default 0.035\n"
    << "  --max-interior-bright <v> default 0.88\n"
    << "  --min-white-map-level <v> default 90\n"
    << "  --ring-scale-min <v>     default 0.42\n"
    << "  --ring-scale-max <v>     default 1.16\n"
    << "  --cell-radius <n>        default 2\n"
    << "  --quiet                  no per-frame log\n";
}

}  // namespace

int main(int argc, char ** argv)
{
  std::string input, output, json_path, rect_dir;
  int max_width = 0;
  int stride = 1;
  int max_frames = 0;
  bool quiet = false;
  bool include_rejected = false;
  rm_auto_aim::NewArmorDetector::Params prm;

  auto needVal = [&](int & i) -> std::string {
    if (i + 1 >= argc) {
      std::cerr << "missing value for " << argv[i] << "\n";
      std::exit(2);
    }
    return argv[++i];
  };

  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--input") input = needVal(i);
    else if (a == "--output") output = needVal(i);
    else if (a == "--json") json_path = needVal(i);
    else if (a == "--max-width") max_width = std::atoi(needVal(i).c_str());
    else if (a == "--stride") stride = std::max(1, std::atoi(needVal(i).c_str()));
    else if (a == "--max-frames") max_frames = std::atoi(needVal(i).c_str());
    else if (a == "--save-rectified") rect_dir = needVal(i);
    else if (a == "--label-scale") prm.label_scale = std::atof(needVal(i).c_str());
    else if (a == "--response-thres") prm.response_thres = std::atof(needVal(i).c_str());
    else if (a == "--close-ksize") prm.close_ksize = std::atoi(needVal(i).c_str());
    else if (a == "--edge-frac") prm.edge_peak_frac = std::atof(needVal(i).c_str());
    else if (a == "--min-digit-score") prm.min_digit_score = std::atof(needVal(i).c_str());
    else if (a == "--min-digit-margin") prm.min_digit_margin = std::atof(needVal(i).c_str());
    else if (a == "--max-interior-bright") prm.max_interior_bright = std::atof(needVal(i).c_str());
    else if (a == "--min-white-map-level") prm.min_white_map_level = std::atof(needVal(i).c_str());
    else if (a == "--ring-scale-min") prm.ring_scale_min = std::atof(needVal(i).c_str());
    else if (a == "--ring-scale-max") prm.ring_scale_max = std::atof(needVal(i).c_str());
    else if (a == "--cell-radius") prm.cell_radius = std::atoi(needVal(i).c_str());
    else if (a == "--quiet") quiet = true;
    else if (a == "--include-rejected") include_rejected = true;
    else if (a == "--help" || a == "-h") { printUsage(); return 0; }
    else {
      std::cerr << "unknown arg: " << a << "\n";
      printUsage();
      return 2;
    }
  }
  if (input.empty()) {
    printUsage();
    return 2;
  }
  if (!rect_dir.empty()) {
    prm.keep_debug_images = true;
    ::mkdir(rect_dir.c_str(), 0755);
  }
  if (!json_path.empty()) {
    const auto pos = json_path.find_last_of('/');
    if (pos != std::string::npos) {
      const std::string dir = json_path.substr(0, pos);
      if (!dir.empty()) ::mkdir(dir.c_str(), 0755);
    }
  }

  // 输入列表
  std::vector<std::string> files;
  int mode = 0;  // 0=image list, 1=video
  if (isDirectory(input)) {
    cv::glob(input + "/*", files, false);
    files.erase(
      std::remove_if(files.begin(), files.end(), [](const std::string & p) {
        return !(endsWith(p, ".png") || endsWith(p, ".jpg") || endsWith(p, ".jpeg") ||
                 endsWith(p, ".bmp"));
      }),
      files.end());
    std::sort(files.begin(), files.end());
  } else if (endsWith(input, ".png") || endsWith(input, ".jpg") || endsWith(input, ".jpeg") ||
             endsWith(input, ".bmp")) {
    files.push_back(input);
  } else {
    mode = 1;
  }

  rm_auto_aim::NewArmorDetector detector(prm);

  std::ofstream json_out;
  if (!json_path.empty()) {
    json_out.open(json_path);
    json_out << "{\n  \"input\": \"" << jsonEscape(input) << "\",\n  \"frames\": [\n";
  }
  bool first_json_frame = true;
  auto writeFrameJson = [&](long long frame_idx, const std::string & name, double time_ms,
                            const cv::Mat & img) {
    if (!json_out.is_open()) return;
    if (!first_json_frame) json_out << ",\n";
    first_json_frame = false;
    json_out << "    {\"frame\": " << frame_idx << ", \"file\": \"" << jsonEscape(name)
             << "\", \"width\": " << img.cols
             << ", \"height\": " << img.rows << ", \"time_ms\": " << fmt(time_ms, 2)
             << ", \"detections\": [";
    const auto & dbg = detector.lastDebug();
    bool first_det = true;
    for (size_t k = 0; k < dbg.size(); ++k) {
      const auto & d = dbg[k];
      const auto & a = d.armor;
      if (!d.accepted && !include_rejected) continue;
      if (!first_det) json_out << ", ";
      first_det = false;
      json_out << "{\"corners\": [";
      for (int c = 0; c < 4; ++c) {
        if (c) json_out << ", ";
        json_out << "[" << fmt(a.corners[c].x, 2) << ", " << fmt(a.corners[c].y, 2) << "]";
      }
      json_out << "], \"center\": [" << fmt(a.center.x, 2) << ", " << fmt(a.center.y, 2)
               << "], \"color\": \"" << (a.color == rm_auto_aim::RED ? "red" : "blue")
               << "\", \"number\": \"" << jsonEscape(a.number) << "\", \"confidence\": "
               << fmt(a.confidence, 4) << ", \"used_white_map\": " << (d.used_white_map ? "true" : "false")
               << ", \"ring_scale\": " << fmt(d.ring_scale, 3) << ", \"ring_scale_y\": "
               << fmt(d.ring_scale_y, 3) << ", \"ring_dx\": "
               << fmt(d.ring_dx, 2) << ", \"ring_dy\": " << fmt(d.ring_dy, 2)
               << ", \"ring_peak\": " << fmt(d.ring_peak, 1) << ", \"ring_coverage\": "
               << fmt(d.ring_coverage, 3) << ", \"ring_mean\": " << fmt(d.ring_mean, 1)
               << ", \"ring_gap\": " << fmt(d.ring_gap, 1) << ", \"ring_outside\": "
               << fmt(d.ring_outside, 1)
               << ", \"interior_bright\": " << fmt(d.interior_bright, 3)
               << ", \"interior_median\": " << fmt(d.interior_median, 1)
               << ", \"digit_score\": " << fmt(d.digit_score, 3) << ", \"digit_margin\": "
               << fmt(d.digit_margin, 3) << ", \"digit_scores\": ["
               << fmt(d.digit_scores[0], 1) << ", " << fmt(d.digit_scores[1], 1) << ", "
               << fmt(d.digit_scores[2], 1) << ", " << fmt(d.digit_scores[3], 1)
               << "], \"accepted\": " << (d.accepted ? "true" : "false")
               << ", \"red_mean\": " << fmt(d.red_mean, 1) << ", \"blue_mean\": "
               << fmt(d.blue_mean, 1) << "}";
    }
    json_out << "]}";
  };

  // 统一处理单帧
  long long processed = 0;
  long long total_frames = 0;
  double total_det_ms = 0.0;
  long long frames_with_det = 0;
  long long total_dets = 0;
  long long color_cnt[2] = {0, 0};
  long long num_cnt[4] = {0, 0, 0, 0};
  bool is_video = false;
  cv::VideoWriter writer;
  int out_w = 0, out_h = 0;
  double fps = 30.0;
  int out_frames_written = 0;

  auto processImage = [&](const cv::Mat & src_bgr, long long idx, const std::string & name) {
    cv::Mat img = src_bgr;
    if (max_width > 0 && img.cols > max_width) {
      const double sc = static_cast<double>(max_width) / img.cols;
      cv::resize(img, img, cv::Size(), sc, sc, cv::INTER_AREA);
    }
    const auto t0 = std::chrono::steady_clock::now();
    auto armors = detector.detect(img);
    const auto t1 = std::chrono::steady_clock::now();
    const double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    total_det_ms += ms;
    total_frames++;
    if (!armors.empty()) {
      frames_with_det++;
      total_dets += static_cast<long long>(armors.size());
      for (const auto & a : armors) {
        color_cnt[a.color == rm_auto_aim::RED ? 1 : 0]++;
        if (a.number == "1") num_cnt[0]++;
        else if (a.number == "3") num_cnt[1]++;
        else if (a.number == "4") num_cnt[2]++;
        else if (a.number == "7") num_cnt[3]++;
      }
    }
    if (!rect_dir.empty()) {
      const auto & dbg = detector.lastDebug();
      for (size_t k = 0; k < dbg.size(); ++k) {
        if (dbg[k].rectified.empty()) continue;
        cv::Mat vis;
        dbg[k].rectified.convertTo(vis, CV_8U);
        cv::applyColorMap(vis, vis, cv::COLORMAP_JET);
        std::ostringstream path;
        path << rect_dir << "/f" << std::setw(5) << std::setfill('0') << idx << "_d" << k
             << ".png";
        cv::imwrite(path.str(), vis);
      }
    }
    writeFrameJson(idx, name, ms, img);
    if (!quiet && (idx % 30 == 0 || armors.size() > 0)) {
      std::cout << "[frame " << idx << "] dets=" << armors.size() << " " << fmt(ms, 1)
                << "ms";
      for (const auto & a : armors) {
        std::cout << " | " << (a.color == rm_auto_aim::RED ? "red" : "blue") << " " << a.number
                  << " (" << static_cast<int>(a.center.x) << "," << static_cast<int>(a.center.y)
                  << ") conf=" << fmt(a.confidence, 2);
      }
      std::cout << "\n";
    }
    // 输出
    if (!output.empty()) {
      cv::Mat ann = img.clone();
      detector.drawResults(ann);
      if (mode == 0) {
        if (isDirectory(output)) {
          std::ostringstream name;
          name << output << "/ann_" << std::setw(5) << std::setfill('0') << idx << ".jpg";
          cv::imwrite(name.str(), ann);
        } else {
          cv::imwrite(output, ann);
        }
      } else {
        if (!writer.isOpened()) {
          out_h = ann.rows;
          out_w = ann.cols;
          writer.open(output, cv::VideoWriter::fourcc('m', 'p', '4', 'v'), fps,
                      cv::Size(out_w, out_h));
        }
        if (writer.isOpened()) {
          writer.write(ann);
          out_frames_written++;
        }
      }
    }
    processed++;
  };

  if (mode == 1) {
    is_video = true;
    cv::VideoCapture cap(input);
    if (!cap.isOpened()) {
      std::cerr << "failed to open video: " << input << "\n";
      return 1;
    }
    fps = cap.get(cv::CAP_PROP_FPS);
    if (fps <= 1.0) fps = 30.0;
    long long frame_idx = 0;
    long long next_proc = 0;
    cv::Mat frame;
    while (cap.read(frame)) {
      if (!frame.empty()) {
        if (frame_idx % stride == 0 && (max_frames <= 0 || processed < max_frames)) {
          processImage(frame, frame_idx, "frame_" + std::to_string(frame_idx));
        }
      }
      frame_idx++;
      if (max_frames > 0 && processed >= max_frames) break;
      (void)next_proc;
    }
    if (writer.isOpened()) writer.release();
  } else {
    for (size_t i = 0; i < files.size(); ++i) {
      if (max_frames > 0 && processed >= max_frames) break;
      cv::Mat img = cv::imread(files[i], cv::IMREAD_COLOR);
      if (img.empty()) {
        std::cerr << "failed to read " << files[i] << "\n";
        continue;
      }
      std::string base = files[i];
      const auto slash = base.find_last_of('/');
      if (slash != std::string::npos) base = base.substr(slash + 1);
      processImage(img, static_cast<long long>(i), base);
    }
  }

  if (json_out.is_open()) {
    json_out << "\n  ]\n}\n";
    json_out.close();
  }

  const double avg_ms = total_frames > 0 ? total_det_ms / static_cast<double>(total_frames) : 0.0;
  std::cout << "\n==== summary ====\n";
  std::cout << "frames=" << total_frames << " with_det=" << frames_with_det
            << " dets=" << total_dets << " avg_det_ms=" << fmt(avg_ms, 2)
            << " (fps~" << fmt(avg_ms > 0 ? 1000.0 / avg_ms : 0.0, 1) << ")\n";
  std::cout << "color: red=" << color_cnt[1] << " blue=" << color_cnt[0]
            << " | numbers: 1=" << num_cnt[0] << " 3=" << num_cnt[1] << " 4=" << num_cnt[2]
            << " 7=" << num_cnt[3] << "\n";
  if (is_video && !output.empty()) {
    std::cout << "annotated video: " << output << " (" << out_frames_written << " frames, "
              << out_w << "x" << out_h << ")\n";
  }
  if (!json_path.empty()) std::cout << "json: " << json_path << "\n";
  return 0;
}
