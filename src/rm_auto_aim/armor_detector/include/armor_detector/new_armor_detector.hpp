// 2027 新装甲板（点阵屏）检测器 —— 纯传统视觉（OpenCV，禁用 DNN）
//
// 外观：外圈 64 颗 LED 灯环 + 内部 12 行点阵数字（1/3/4/7），红/蓝队色。
// 输出语义：
//   - 4 角点 TL, TR, BR, BL = 灯环可见外缘（≈内框开口，物理 112.4 x 99.6 mm 外接矩形）
//   - 颜色 red / blue、编号 1/3/4/7、置信度
//
// 算法流程：
//   1. 颜色超量图 resp = max(R-max(G,B), B-max(R,G))；白点图 white = min(R,G,B)
//   2. resp 阈值 + 形态学闭运算 -> 连通域 -> 凸包/四边形近似 -> 粗四边形
//   3. 沿四边法向找“局部峰值 * edge_peak_frac”的亚像素等值线 -> 鲁棒直线拟合 -> 求交
//   4. 粗四边形透视矫正到标准正视画布（225x199，2 px/mm），在灯环 64 颗 LED 的理论位置上
//      搜索尺度/平移 (s, dx, dy)，使灯环采样响应最大 -> 得到真实灯环 LED 网格
//   5. 用 (s, dx, dy) 把物理灯环外缘四角 (±56.2, ±49.8 mm) 逆映射回原图，作为最终角点
//      （抵消 bloom 让粗四边形外扩的影响）
//   6. 数字识别：在灯环网格上采样官方点阵模板 on/off cells 打分，选 1/3/4/7 中 contrast 最大者
//   7. 验证：内区亮占比/中位数（拒红桶等实心亮物）、灯环覆盖率/对比度、数字得分/置信间隔
//
// 红/蓝/白三种渲染都能工作：仿真 HDR 下 LED 灯珠接近白色、屏幕蓝/红发光，用 white 图；
// 实拍相机灯环是饱和红/蓝、屏幕较暗，用 resp 图。两种图各自拟合灯环，选得分高的。

#ifndef ARMOR_DETECTOR__NEW_ARMOR_DETECTOR_HPP_
#define ARMOR_DETECTOR__NEW_ARMOR_DETECTOR_HPP_

#include <array>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "armor_detector/armor.hpp"

namespace rm_auto_aim
{

class NewArmorDetector
{
public:
  struct Params
  {
    // ---- 候选提取 ----
    double response_thres = 50.0;   // 颜色超量阈值（0-255）
    int close_ksize = 7;            // 形态学闭运算核大小（连接灯环 LED）
    double min_contour_area = 450.0;
    double min_side_px = 16.0;      // 灯环外缘最小边（像素）
    double max_side_px = 1800.0;
    double min_aspect = 0.30;       // 宽/高（斜视侧板可到 0.4 左右）
    double max_aspect = 2.8;
    int max_candidates = 12;        // 每帧最多精修候选数

    // ---- 边缘/角点 ----
    double edge_peak_frac = 0.5;    // 灯环外缘 = 沿边法向局部峰值 * frac 的位置
    int edge_samples = 28;
    double edge_search_frac = 0.14; // 法向搜索半径 = clamp(边长的 14%, ...)
    double edge_min_search_px = 6.0;
    double edge_max_search_px = 30.0;
    double edge_min_peak = 40.0;

    // ---- 灯环网格拟合 ----
    // 物理尺寸（mm）：环外缘 112.4 x 99.6；LED 间距 6.4；数字模板见 cpp
    double ring_outer_width_mm = 112.4;
    double ring_outer_height_mm = 99.6;
    double ring_scale_min = 0.42;
    double ring_scale_max = 1.16;
    int cell_radius = 2;            // LED 采样窗口半径（正视图 px，5x5）
    double outside_margin_mm = 4.0; // 灯环外侧采样偏移（用于惩罚缩小的错误对齐）
    // 实拍连续亮环的 bloom 膨胀经验修正：按参考视频伪 GT 标定（参考绿框 ≈ 50% 响应框的
    // 0.91x/0.94y；本检测器在参考样本上测得 1.19x/1.17x，综合取 0.90/0.94）。
    // 仿真白点灯环走单应拟合，不使用该修正。
    double resp_scale_corr_x = 0.90;
    double resp_scale_corr_y = 0.94;
    // 候选评估正视图外扩系数（避免仿真 native 的紧贴灯环在正视图边缘被裁切）
    double rect_expand = 1.28;
    double rect_expand_retry = 1.80;  // 首轮点阵拟合失败时（候选框偏移/裁切）用更大外扩重试
    // 白点/亮点灯环：自适应阈值 = clamp(rel * p99.5, floor, cap)
    double white_dot_thres = 140.0; // white 图灯珠阈值上限
    double dot_white_rel = 0.42;    // white 图自适应阈值比例（× p99.5）
    double dot_white_min_level = 55.0;
    double dot_resp_rel = 0.55;     // 暗屏 resp 图自适应阈值比例（× p99.5；JPEG 色度模糊后需更高阈值分离灯珠）
    double dot_resp_min_level = 20.0;
    int min_white_dots = 14;        // 至少多少个亮点才走“点阵灯环”拟合
    double resp_dot_max_bg = 45.0;  // 正视图 resp 背景中位数低于此值才走“暗屏点阵”拟合
    double dot_match_frac = 0.36;   // 点阵匹配容差 = frac * 当前网格 pitch
    double dot_match_min_px = 2.2;
    double dot_match_max_px = 4.2;
    int dot_refine_iters = 6;
    double min_ring_peak = 45.0;
    double min_ring_coverage = 0.50;

    // ---- 验证 ----
    double max_interior_bright = 0.93;   // 内区亮像素占比上限（拒实心桶/白块）
    double min_interior_bright = 0.004;  // 内区至少要有点阵数字
    double max_interior_median_ratio = 0.90;  // 内区中位数 / 灯环峰值 上限
    double min_white_map_level = 90.0;   // white 图灯环平均亮度达到此值才优先用 white 图
    double min_digit_score = 0.12;       // (best_on - best_off) / ring_peak
    double min_digit_margin = 0.035;     // (best - second) / ring_peak
    double min_digit_coverage = 0.55;    // 最佳数字 ON cells 中亮像素比例
    // 数字置信不足时降级为“无编号”仍保留检测（实拍远帧 bloom 下数字常不可辨），
    // 但要求更强的灯环证据，避免红桶/蓝贴纸等实心亮物被当板。
    double no_number_min_ring_peak = 85.0;
    double no_number_min_ring_coverage = 0.80;
    double min_color_ratio = 1.05;

    // ---- 输出 ----
    double label_scale = 1.0;       // 标签字号缩放（按图像高度自适应后再乘）
    bool keep_debug_images = false; // 保存矫正后的响应图用于离线调试
  };

  struct DebugDetection
  {
    Armor armor;
    bool accepted = false;
    bool used_white_map = false;
    bool used_resp_dots = false;
    int dot_count = 0;
    int dot_inliers = 0;
    std::array<cv::Point2f, 4> quad{};  // 精修后的候选四边形（原始图像坐标）
    double rect_expand_used = 0.0;
    double ring_scale = 1.0;
    double ring_scale_y = 1.0;
    double ring_dx = 0.0;
    double ring_dy = 0.0;
    double ring_peak = 0.0;
    double ring_mean = 0.0;
    double ring_gap = 0.0;
    double ring_coverage = 0.0;
    double ring_outside = 0.0;
    double interior_bright = 0.0;
    double interior_median = 0.0;
    double digit_score = 0.0;
    double digit_margin = 0.0;
    std::array<double, 4> digit_scores{{0.0, 0.0, 0.0, 0.0}};  // 1,3,4,7
    std::array<double, 4> digit_coverage{{0.0, 0.0, 0.0, 0.0}};
    double red_mean = 0.0;
    double blue_mean = 0.0;
    cv::Mat rectified;  // CV_32F 225x199，仅 keep_debug_images 时填充
    cv::Mat rectified_white;  // 可选：white 图正视图
  };

  NewArmorDetector();
  explicit NewArmorDetector(const Params & params);

  /// 输入 BGR 8UC3（或 8UC1），输出新装甲板检测结果（Armor.merge 语义见 BRIEF）
  std::vector<Armor> detect(const cv::Mat & bgr);

  /// 在图像上绘制检测结果：绿色四边形 + 左上角黄点/其余白点 + “红 1 号”标签
  void drawResults(cv::Mat & bgr) const;

  const std::vector<DebugDetection> & lastDebug() const { return debug_; }
  const Params & params() const { return params_; }
  Params & mutableParams() { return params_; }

private:
  Params params_;
  std::vector<DebugDetection> debug_;
};

}  // namespace rm_auto_aim

#endif  // ARMOR_DETECTOR__NEW_ARMOR_DETECTOR_HPP_
