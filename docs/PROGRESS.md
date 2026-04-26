# 开发进度（IBMR）

> 最后更新：2026-04-27

## 给协作者与 Agent 的约定

**每次开始开发或承接新任务时，先阅读本文档**，再读 `docs/system_design_and_homework_roadmap.md` 中与当前 HW 对应的章节。  
本文档是「仓库里实际做到了哪一步」的单一事实来源；避免重复造轮子、避免在已过时的假设上改代码。

---

本文档跟踪**自研** `codes/` 流水线相对课程设计（[`system_design_and_homework_roadmap.md`](system_design_and_homework_roadmap.md)）的完成情况；参考实现 `ImageBasedModellingEdu/` 仅作对照，不统计为「已实现」。

---

## 总览

| 里程碑 | 状态 | 说明 |
|--------|------|------|
| 周 1–2 / HW1（骨架 + math/io + 基础几何与匹配） | **已完成 MVP** | 见下节与 [`hw1/week1_2_setup_and_hw1.md`](hw1/week1_2_setup_and_hw1.md) |
| 周 3–4 / HW2（三角化、PnP、两视点 BA、`sfm` 草图） | **已完成 MVP** | 见下节与 [`hw2/week3_4_hw2.md`](hw2/week3_4_hw2.md) |
| 周 5–7 / HW3（增量式 SfM、tracks、导出） | **已完成 MVP** | 见下节；路线图 §5.2「周 5–7」 |
| 周 8–9 / HW4（MVS 深度估计与融合） | **已完成 MVP** | 见下节「HW4」 |
| HW5–HW8 | 未开始 | 按路线图 §5.2 推进 |

---

## 已完成（周 1–2 / HW1）

### 仓库与工程

- **CMake 根目录**：全部可构建代码在 [`codes/`](../codes/)，`cmake -S codes -B codes/build` 或 `cd codes && cmake -S . -B build`。
- **第三方依赖**：[`codes/third_party/`](../codes/third_party/) 使用 **git submodule**（Eigen、stb、nlohmann/json、googletest），不使用 `FetchContent`。说明见 [`codes/third_party/README.md`](../codes/third_party/README.md)。
- **配置与数据占位**：[`codes/configs/`](../codes/configs/)（如 `hw1_ransac.json`）、[`codes/datasets/README.md`](../codes/datasets/README.md)。
- **默认路径**：`demo_hw1` / `demo_hw2` 通过 `configure_file` 生成 `ibmr_paths.h`（`IBMR_CODES_DIR`），避免依赖运行时 CWD。

### 模块与功能

| 模块 | 路径 | 内容 |
|------|------|------|
| `math` | `codes/modules/math/` | Eigen 约定、`SkewSymmetric`、2D Hartley 归一化 |
| `io` | `codes/modules/io/` | `stb_image` 读图；2D–2D 对应文件解析（支持首行点数 `N`） |
| `geometry` | `codes/modules/geometry/` | 归一化八点法 F、秩 2 修正、Sampson、RANSAC-F、由 F+K 恢复 R,t（cheirality 抽样）；**HW2 起**：公开 DLT 三角化、`pnp`（DLT + RANSAC + GN 细化） |
| 应用 | `codes/apps/demo_hw1.cpp` | `fundamental`；可选 OpenCV 时 `match`（ORB + Lowe ratio + PNG 可视化导出） |
| 测试 | `codes/tests/` | `test_math.cpp`、`test_geometry_fundamental.cpp`（HW1 相关） |

### 验收与文档

- **`ctest`**：含 HW1 相关用例（skew、归一化、合成 F/位姿）；**全量**见下节「测试矩阵」。
- **冒烟**：`demo_hw1 fundamental` + 参考 `correspondences.txt` 可跑通。
- **经验沉淀**：[`AGENTS.md`](../AGENTS.md)、`.cursor/rules/toolchain-dependencies.mdc`。

### 已知限制 / 技术债（HW1 相关）

- 畸变：`UndistortNormalized` 仍为 stub。
- `demo_hw1` 内参 **K 为占位默认值**，未接真实标定或配置文件。
- ORB `match` 需本机 OpenCV（`IBMR_WITH_OPENCV` 默认 ON）；匹配结果写入 PNG（默认 `match_<图1stem>_vs_<图2stem>.png`，可用 `--out` 覆盖）。

---

## 已完成（周 3–4 / HW2）

### 模块与功能

| 模块 | 路径 | 内容 |
|------|------|------|
| `geometry` | `triangulation.hpp` / `triangulation.cpp` | 两视 DLT 齐次三角化、深度符号辅助函数；`pose_from_fundamental` 复用实现 |
| `geometry` | `pnp.hpp` / `pnp.cpp` | DLT PnP（≥6 点）、`RansacPnpDlt`、`RefinePnpGaussNewton`（6 DoF，有限差分雅可比）；内点集在 RANSAC 末尾按最终位姿重算 |
| `sfm` | `codes/modules/sfm/` | `Track` / `Observation`、`reprojection` 内联、`RunBundleAdjustmentTwoViewPointsOnly`（固定两相机外参、只对世界点做块 GN） |
| 应用 | `codes/apps/demo_hw2.cpp` | 合成两视：与 `test_geometry_hw2` 同族的世界系盒子采样 + 双相机深度拒绝；新增 `min_cam1_points_in_frame` 场景筛选（默认 `>=16/24`）保证右图可读；必要时重抽 `R1`；可选 `--viz` PNG（分面框线、残差线、in-frame 统计）；PnP 分阶段诊断（Pre-GN / Post-GN）与健康检查（PASS/WARN）；噪声三角化、cam1 上 RANSAC PnP + GN、两视 BA |
| 配置 | `codes/configs/hw2_pnp_ransac.json` | PnP RANSAC / 阈值 / GN 与 BA 迭代、`min_cam1_points_in_frame`、像素噪声、随机种子 |

### 测试矩阵（当前）

| 文件 | 用例 |
|------|------|
| `test_math.cpp` | `SkewSymmetric`, `NormalizePoints2d` |
| `test_geometry_fundamental.cpp` | `Fundamental.SyntheticHighInlierRate` |
| `test_geometry_hw2.cpp` | `Triangulation.SyntheticNoiselessLowError`, `Pnp.SyntheticRecoverPose`, `BundleAdjustment.RmsDecreasesWithNoisyTriangulationInit` |

（HW3 起全仓库单测条数见上「HW3」小节测试矩阵表。）

### 文档

- HW2 说明与命令：[`docs/hw2/week3_4_hw2.md`](hw2/week3_4_hw2.md)（若与实现细节有出入，以 `codes/` 与本文档为准）。

### 已知限制 / 技术债（HW2）

- **Demo 合成数据**：与单测一致在**世界系**正半空间盒子内采样并拒绝 `Z_{c0},Z_{c1}<\varepsilon`；若随机 `R1` 与盒子不相交则自动重抽旋转（最多 256 次）；并要求 cam1 画布内点数达到 `min_cam1_points_in_frame` 才接受场景。仍须保证观测与 `K,R,t` 一致；`pixel_noise_std=0` 可作无噪声对照。
- **BA 与 PnP 解耦**：`demo_hw2` 里 BA 使用**真值** `R0,t0,R1,t1`，不消费 PnP 输出；**BA 指标正常不能证明 PnP 正确**。
- **PnP**：当前为 DLT + RANSAC + GN，非 EPnP；退化配置（近平面、极少内点）未单独分类报错。
- **BA**：仅优化路标点，外参固定；未做联合相机–结构 BA（留给后续 HW3+）。

---

## 已完成（周 5–7 / HW3）

### 模块与功能

| 模块 | 路径 | 内容 |
|------|------|------|
| `sfm` | `bundle_adjustment.hpp` / `.cpp` | `RmsReprojectionNView`、`RunBundleAdjustmentNViewPointsOnly`（固定 N 相机外参、世界点块 GN）；`RunBundleAdjustmentNViewJoint`（相机+世界点联合 BA，Eigen MVP） |
| `sfm` | `build_tracks.hpp` / `.cpp` | 由多视 `PairwiseMatches` 做 union–find 合并 tracks；同视多特征冲突时丢弃该连通分量 |
| `sfm` | `incremental_sfm.hpp` / `.cpp` | 共视统计选初始对；RANSAC F + `RecoverPoseFromFundamental` 初始化；增量 PnP（RANSAC DLT + GN）注册新视；两视三角化扩展路标；按配置的周期性 **点-only** 全局 BA；退化场景英文 `message` |
| `sfm` | `export_reconstruction.hpp` / `.cpp` | 稀疏点 ASCII PLY；相机外参 `nlohmann/json` 导出（`R_row_major`、`t`） |
| 应用 | `codes/apps/demo_hw3.cpp` | 合成四视：全视 tracks、增量 SfM、默认写出 `build/hw3_demo_{points.ply,cameras.json}`；`--config` / `--out` |
| 应用 | `codes/apps/run_hw3_real.cpp` | 真实序列：ORB 全对匹配、`BuildTracksFromPairwiseMatches`、增量 SfM；分阶段中间目录 `features/matches/tracks/sparse` |
| `io` | `feature_matching.hpp` / `.cpp` | 可复用 ORB 提取与 pair matching（OpenCV 开启时生效） |
| 配置 | `codes/configs/hw3_incremental.json`, `codes/configs/hw3_real_orb.json` | F / PnP / BA / 联合 BA 开关与阻尼、真实 ORB 阈值参数 |

### 测试矩阵（当前）

| 文件 | 用例 |
|------|------|
| `test_sfm_incremental.cpp` | `BuildTracks.PairwiseMergesToMultiViewTracks`、`BuildTracks.ConflictingComponentsAreDropped`、`IncrementalSfM.FourViewNoiselessConverges`、`IncrementalSfM.RejectsLowParallaxInitialization`、`BundleAdjustment.NViewPointsLowersRmsOnThreeCameras`、`BundleAdjustment.JointNViewLowersRmsWithPoseAndPointPerturbation` |

默认 `IBMR_BUILD_TESTS=ON` 时 **`ctest` 共 17 条**（含 HW1/HW2/HW3/HW4 回归增强）。

### 已知限制 / 技术债（HW3）

- **真实数据管线**：已接 `run_hw3_real`（ORB 全对匹配 + 两视几何筛选 + 分阶段目录 + 增量 SfM）；默认数据入口为 `codes/third_party/SfM_quality_evaluation/Benchmarking_Camera_Calibration_2008/`。`fountain-P11` 已可稳定完成初始化并产出 sparse 结果。
- **联合 BA**：已提供 Eigen MVP（支持固定第一/第二相机的 gauge 约束）；尚未接 Ceres 后端与 robust loss。
- **Gauge**：尺度由两视 F / 三角化决定；未接度量尺度对齐或 GPS。

---

## 已完成（周 8–9 / HW4）

### 模块与功能

| 模块 | 路径 | 内容 |
|------|------|------|
| `mvs` | `codes/modules/mvs/depth_estimation.*` | 多视图深度估计 MVP：每参考视图进行离散深度采样，基于 patch NCC 评分，输出 `DepthMap(depth, confidence)`；已修复 source 图像加载失败时的视图索引错位 |
| `mvs` | `codes/modules/mvs/fusion.*` | 深度融合 MVP：按置信度筛选并做多视重投影一致性检查，导出带 RGB 的稠密点云；一致性判定改为 source 视图深度采样与几何深度比对 |
| 应用 | `codes/apps/run_hw4_real.cpp` | 读取 `run_hw3_real` 导出的 `sparse/cameras.json` 与真实图像，逐视图估深并导出 `dense/depth_view_*.txt` 与 `dense/dense_points.ply` |
| 配置 | `codes/configs/hw4_mvs.json` | 邻域视图数、patch 半径、深度采样范围/数量、NCC 阈值、融合一致性阈值 |
| 测试 | `codes/tests/test_mvs_hw4.cpp` | `MvsHw4.AutoDepthRangeEstimatedFromBaselines`、`MvsHw4.DepthMapHandlesMissingSourceImagesSafely`、`MvsHw4.FusionReprojectionConsistencyRejectsInconsistentDepth` |

### 验收与输出

- 输出目录：`<out_root>/<run_name>/dense/`，包含每视图深度文本和融合稠密点云。
- 可执行：`run_hw4_real --dataset <sequence_dir> --sparse <hw3_run_root>/sparse --config configs/hw4_mvs.json`。
- 与路线图「周 8–9：MVS + HW4」目标对齐：已具备深度估计、融合与基本一致性过滤链路。

### 已知限制 / 技术债（HW4）

- 当前深度搜索为均匀离散采样，未做金字塔 coarse-to-fine 与亚像素优化。
- 融合阶段已从“同像素重投影误差”修正为“跨视图深度一致性”，但仍是轻量阈值版，尚未接完整 photometric + geometric joint consistency。
- 已支持按相机基线和焦距自动估计深度范围；在极小基线或纯旋转场景下仍可能退化到不稳定范围，后续需融合稀疏点统计进一步约束。

---

## 经验教训（摘要，详情见 AGENTS.md）

- 调试几何流水线时：**先区分**「合成数据 / 观测是否良定」与「算法实现」；单测通过而 demo 失败时，对照两者数据生成是否一致。
- **进度与约定**只维护在本文档 + `AGENTS.md` / `.cursor/rules` 的交叉引用中，避免口头状态漂移。

---

## 下一步（建议顺序）

1. **HW3 扩展**：在 `run_hw3_real` 基础上提升真实场景鲁棒性（pair 选择策略、outlier 抑制）并推进 Ceres 后端。
2. **HW1 收尾（可选）**：从 `configs` 读取 K；简单径向畸变。
3. **HW5 前置**：统一日志与 `codes/configs` 分阶段模板，为后续流水线打基础。
4. **HW2 demo 加固**：已完成——`demo_hw2` 与 `test_geometry_hw2` 同族世界系采样；新增 `min_cam1_points_in_frame` 约束、PnP 分阶段诊断 + health check、可选 `--viz`（残差线与 in-frame 统计）。

---

## 快速验证命令

```bash
git submodule update --init --recursive
cd codes && cmake -S . -B build && cmake --build build -j && ctest --test-dir build --output-on-failure
./build/demo_hw1 fundamental ../ImageBasedModellingEdu/examples/task1/correspondences.txt
./build/demo_hw2
./build/demo_hw3
./build_opencv/run_hw3_real --dataset third_party/SfM_quality_evaluation/Benchmarking_Camera_Calibration_2008/fountain-P11 --config configs/hw3_real_orb.json --run-name smoke_fountain_p11
./build_opencv/run_hw4_real --dataset third_party/SfM_quality_evaluation/Benchmarking_Camera_Calibration_2008/fountain-P11 --sparse build/out/smoke_fountain_p11/sparse --config configs/hw4_mvs.json --run-name smoke_fountain_p11_hw4
```

（若参考数据路径不同，请自行替换 `demo_hw1` 第二行路径。）
