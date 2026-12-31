# ref_frames（已精简，约 3 MB）

本目录是参考视频 BV1sL22zrEkM 的关键帧/截图，供 team 直接查看。完整临时图（含用户 4K 视频帧、仿真点阵图等
共 70 个文件）保留在 `/tmp/rmframes/`，本目录只保留最常用的一小部分：

- `ref_layout_5m_red4.jpg` / `ref_layout_2m_red4.jpg` / `ref_layout_3m_blue7_x2.jpg`：852×480 原始帧，分别对应
  三段场景（15 mm/约5 m/平视 红4、24 mm/约2 m/俯视 红4、24 mm/约3 m/平视 蓝7×2）的完整版式。
- `ref_full_90.png`：t=90 s 帧的 2× 放大（1704×960），版式/图例/标签最清楚；注意它只是 480p 帧的双三次 2× 放大。
- `ref_plate_30.png`（红4）、`ref_plate_45.png`（红1）、`ref_plate_75.png`（蓝3）：Lead 之前裁的局部放大图。
- `f_00s.jpg` … `f_46s.jpg`：0–46 s 每 2 s 一帧的缩略总览（960×540）。
- `cover.jpg`：B 站封面；`distractor.png`：用户 4K 视频里的红色塑料桶干扰项；`side_armor.png`：用户视频侧板。

注意：`ref_plate_*.png` 等图上的绿色四边形/黄白角点就是参考视频自带的 overlay；伪 GT 抽取与去 overlay 版本
见 `../ref_gt.json`、`../ref_samples/`。
