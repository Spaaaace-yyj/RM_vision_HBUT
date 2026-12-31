# Sources / provenance for the RM 2027 V1.1.0 manual check

Checked on 2026-12-31 (Asia/Shanghai). All files below were fetched from official
RoboMaster sources; no simulator/detector repository file was modified.

## 1. Official rules / resources centre (where the V1.1.0 PDFs live)

- Wiki page: <https://bbs.robomaster.com/wiki/20204847/1969149>
  ("RMUC 2027 比赛规则文件 Competition Rules", maintained by **RoboMaster 高校赛务**).
  The page is JS-rendered; a plain GET returns only the Nuxt shell, so the attachment
  table was read through the site's own JSON API:
  - `POST https://bbs.robomaster.com/developers-server/rest/posts/info/1969149`
    with JSON body `{}` and `Referer: https://bbs.robomaster.com/wiki/20204847/1969149`.
    Response `data.htmlContent` contains the Chinese/English document tables with
    `data-file-md5` / `data-file-len` and direct OSS URLs.
- The wiki attachment table lists (Chinese edition):
  | Document | Version | Release date |
  |---|---|---|
  | 比赛规则手册 Rule Manual | V1.1.0 | 2026-12-30 |
  | 比赛规则手册 | V1.0.0 | 2026-10-15 |
  | 制作规范手册 Robot Specification Manual | **V1.1.0** | **2026-12-30** |
  | 制作规范手册 | V1.0.0 | 2026-10-15 |
  | 参赛手册 Participant Manual | V1.1.0 | 2026-12-17 |
  | English editions | V1.0.0 | 2026-10-28 / 2026-10-20 |

## 2. Files actually downloaded and checked

### 2.1 制作规范手册 V1.1.0 (primary source for this check)

- Title on cover/file: **RoboMaster 2027 机甲大师高校系列赛机器人制作规范手册V1.1.0（20261230）.pdf**
- Direct URL (OSS):
  <https://hz-rm-bbs-web-prod.oss-cn-hangzhou.aliyuncs.com/upload/39696/cbceb2b4a6c645dc9c627b0acc0c2e99/RoboMaster%202027%20%E6%9C%BA%E7%94%B2%E5%A4%A7%E5%B8%88%E9%AB%98%E6%A0%A1%E7%B3%BB%E5%88%97%E8%B5%9B%E6%9C%BA%E5%99%A8%E4%BA%BA%E5%88%B6%E4%BD%9C%E8%A7%84%E8%8C%83%E6%89%8B%E5%86%8CV1.1.0%EF%BC%8820261230%EF%BC%89.pdf>
- Size: **19,808,615 bytes**; MD5 **940cbeedd43439d0af8d55fb8a5be5a2**
  (matches the wiki attachment metadata `data-file-md5` / `data-file-len` exactly);
  SHA-256 `95b3d3c5d426871b8d48a32109ddae11df0bf7279a14ebbc2064606afbaccb0b`.
- PDF metadata: 101 pages, A4, encrypted (print/copy allowed, change/notes not allowed),
  `CreationDate: Wed Dec 30 18:19:41 2026 CST`, author "Maruko Pi".
- Page mapping: **PDF page = printed page + 1** (PDF p2 = printed p1, ..., PDF p65 = printed p64).
- Key locations used in the report:
  | Topic | Printed p. | PDF p. |
  |---|---|---|
  | 修改日志 (2026.12.30 V1.1.0) | 1 | 2 |
  | §2.1.4 视觉特征, S32/S33 + dot-matrix bullet | 16 | 17 |
  | 表 3-3 机器人裁判系统机载端模块配置 (小装甲模块 4/4/0/4/0/0) | 49 | 50 |
  | §3.6, 图 3-16 装甲模块示意图 + S123 | 64 | 65 |
  | S124 (75° / 15° installation) + S125 | 65–66 | 66–67 |
  | 附录 3 装甲模块灯效示意图 (附录图 3–14) | 94–99 | 95–100 |

- Local temporary copy used for processing (not committed): `/tmp/manual_v110/spec_v110.pdf`.
  Only excerpt images/JPEGs and the key text are stored in this folder (size control).

### 2.2 制作规范手册 V1.0.0 (for diff)

- Direct URL:
  <https://hz-rm-bbs-web-prod.oss-cn-hangzhou.aliyuncs.com/fe96f58dd62543caa97436a233ec3aab1792048283121/RoboMaster%202027%20%E6%9C%BA%E7%94%B2%E5%A4%A7%E5%B8%88%E9%AB%98%E6%A0%A1%E7%B3%BB%E5%88%97%E8%B5%9B%E6%9C%BA%E5%99%A8%E4%BA%BA%E5%88%B6%E4%BD%9C%E8%A7%84%E8%8C%83%E6%89%8B%E5%86%8CV1.0.0%EF%BC%8820261015%EF%BC%89.pdf>
- Size 18,240,763 bytes, MD5 39175fdc1c263b10ec44727c5689c329, 91 pages,
  CreationDate 2026-10-15 14:55:47 CST.
- Findings: V1.0.0 has **no** armor-module dimension figure (its 图 3-16 is
  "机器人坐标系示意图") and only Appendix 1 (17mm speed-monitor adapter drawing) and
  Appendix 2 (4 sticker figures: 前哨站装甲贴纸, 前哨站飞镖检测模块贴纸, 基地小装甲贴纸,
  基地飞镖检测模块贴纸). S120 (printed p.62) said "装甲模块**不含侧灯**的两条边与 XY 平面
  夹角小于 5°"; V1.1.0 S124 (printed p.65) says "装甲模块**上下两条边**与 XY 平面夹角小于 5°".
  So the unified dot-matrix armor module drawing (图 3-16), Appendix 3 (附录图 3–14) and the
  V1.1.0 S-numbering are all new/changed in V1.1.0.

### 2.3 2025 spec manual (for the unlabelled 135 mm body width)

- `RoboMaster 2025 机甲大师高校系列赛机器人制作规范手册V1.2.0 (20250403).pdf`,
  <https://terra-1-g.djicdn.com/b2a076471c6c4b72b574a977334d3e05/RoboMaster%202025%20%E6%9C%BA%E7%94%B2%E5%A4%A7%E5%B8%88%E9%AB%98%E6%A0%A1%E7%B3%BB%E5%88%97%E8%B5%9B%E6%9C%BA%E5%99%A8%E4%BA%BA%E5%88%B6%E4%BD%9C%E8%A7%84%E8%8C%83%E6%89%8B%E5%86%8CV1.2.0%20(20250403).pdf>
- 图 3-16 小装甲模块示意图 (printed p.66): body **135 mm** wide, side-view height
  **125 mm**, depth 38 mm; 图 3-17 大装甲模块 230 mm wide. 2027 has **no large armor**
  module (0 grep hits for "大装甲" in V1.1.0); robot armor is still called 小装甲模块 in
  the configuration tables and uses the unified drawing.

### 2.4 Community references (indirect evidence only)

- RoboMaster article <https://bbs.robomaster.com/article/1985797>
  ("RM2027 装甲板数据集转换器").
- GitHub <https://github.com/Passion-Vision-org/ArmorDatasetConverter>
  (checked via jsDelivr/API on 2026-12-31):
  - README states 2027 geometry as small armor `0.141 × 0.125 m` with unified normalized
    keypoints `[[0.158,0.086],[0.158,0.906],[0.844,0.906],[0.844,0.086]]` → 96.726 × 102.5 mm
    keypoint rectangle (a community/legacy keypoint convention, **not** the official
    111×96 effective detection area or the 112.4×99.6 LED ring envelope).
  - `assets/dot_pastes/raw_64x64/*.png` are **64×64 pixel digit textures** for data
    augmentation / a 64×64 LED-matrix demo; "64×64" is a texture/export resolution, not the
    physical armor LED count or resolution. Official Appendix 3 photos show a sparse
    64-LED ring + 12-row digit (see `verify_appendix3_lattice.py`).
  - README itself notes official armor appearance/parameters were not yet final when written.
- Official demo video post (new armor module): <https://bbs.robomaster.com/article/2320889>
  ("RMU 2027 新装甲模块演示视频"; attachment 新装甲板视频素材-无声音.zip; the post notes
  "具体参数与机制以规范文件为准").

## 3. Files in this folder

| File | Contents |
|---|---|
| `spec_v110_page64_fig3-16_full.png` | PDF p65 / printed p64 full page with 图 3-16 |
| `fig3-16_front_side.png` | Fig 3-16 top view (141 / 136 / 125 / 75 / 40 / 112°) |
| `fig3-16_detail_111x96_A-A.png` | Fig 3-16 effective-area detail (111/101/96/86, A-A 2.5) |
| `fig3-16_detail_annotated.png` | Same, with measured effective area (green) vs aperture step (blue) |
| `zoom_toprow_leds_full_domes.jpg` | Official 红1 photo zoom: top-row LED domes are complete, not clipped |
| `zbuffer_front_visible_clipping.png` | Direct +X orthographic z-buffer render of the sim OBJs: top/bottom LEDs clipped (visible 111.8×97.2 mm) |
| `appendix3_red_{1,3,4,7}.jpg`, `appendix3_blue_{1,3,4,7}.jpg` | Official Appendix 3 robot photos extracted from the PDF |
| `appendix3_contact_sheet.jpg` | 2×4 contact sheet of the 8 robot photos |
| `mask_*.png` | PDF alpha masks used for exact body-outline scaling (8-bit; blue_3 has no mask) |
| `manual_v110_key_text.txt` | Key clauses/captions extracted from the official PDF |
| `appendix3_lattice_results.txt` | Output of `verify_appendix3_lattice.py` |
| `mesh_clipping_results.txt` | Output of `verify_mesh_clipping.py` |
| `verify_appendix3_lattice.py` | Independent LED-lattice check against the 8 official photos |
| `verify_mesh_clipping.py` | Asset-envelope + bezel-clipping analytic calculation (run assets builder to /tmp/meshcheck first) |
| `verify_mesh_zbuffer.py` | Direct OBJ z-buffer render/measurement of visible LED envelope (no MuJoCo/camera needed) |

Reproduce the mesh check without touching the repo:

```bash
python3 ~/RM_auto_aim_sim/tools/build_new_armor_assets.py --out-dir /tmp/meshcheck
python3 verify_mesh_clipping.py
python3 verify_appendix3_lattice.py
```
