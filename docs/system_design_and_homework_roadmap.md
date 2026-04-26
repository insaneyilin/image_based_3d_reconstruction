# Image-Based 3D Reconstruction：从零实现的设计报告与作业路线图

本文档面向「不直接复用 `ImageBasedModellingEdu` 源码实现、自行搭建一套基于图像的三维重建系统」的目标，结合课程文档与参考工程的能力边界，给出**代码库设计**与**八次作业分阶段推进**方案。

---

## 1. 事实基线与约束

### 1.1 课程知识主线（文档来源）

| 阶段 | 内容要点 | 参考文档 |
|------|----------|----------|
| 图像与特征 | 采样/量化、邻域与距离；Harris、SIFT/DoG、FAST/ORB；描述子与 Lowe ratio test | `overview.md`、`lectures/ch1.md`、`lectures/ch2.md` |
| 相机与对极几何 | 针孔模型、K/R/t、畸变；E/F/H、对极约束；RANSAC | `overview.md`、`lectures/ch3.md` |
| SfM | 三角量测、PnP、BA（LM、Schur）、增量式流程 | `overview.md`、`lectures/ch4.md` |
| 稠密与表面 | 光度一致性、MVS、深度融合；Delaunay、SDF、Marching Cubes | `lectures/ch5.md`、`lectures/ch6.md` |
| 纹理 | MRF 视角选择、接缝与泊松编辑 | `lectures/ch7.md` |

### 1.2 参考工程 `ImageBasedModellingEdu` 的能力边界（仅作方法与流程对照）

- **技术栈**：C++11 + CMake；依赖含 Eigen、libpng/libjpeg/libtiff；部分示例依赖 OpenGL/GLEW/GLUT 与 `3rdParty`（MRF/GCO 等）。
- **模块划分**（README 摘要）：`core`（图像/深度/网格/视图与 IO）、`math`、`util`、`features`、`sfm`、`mvs`、`surface`、`texturing`、`examples`。
- **示例任务目录**：`examples/CMakeLists.txt` 仅包含 `task1`、`task2`、`task3`、`task4`、`task6`、`task7`、`task8`；**不存在独立 `task5` 子目录**。典型端到端命令示例：`task3-1_incremental_sfm` 输入图像目录与输出场景目录。

### 1.3 本项目的明确约束

- **不复用**参考仓库中的实现代码与拷贝粘贴式移植；可对照其**阶段划分、数据流与验收思路**。
- **代码内注释、日志与打印提示使用英文**（与课程仓库约定一致）。
- 新系统建议仍采用 **C++ + CMake** 作为主实现语言，便于与课程几何/优化内容对齐；可视化可与 task8 类似单独分层（OpenGL 或独立查看器）。

---

## 2. 新代码库总体设计

### 2.1 设计原则

1. **阶段化流水线**：每一阶段有明确的输入/输出契约与可序列化中间结果，便于调试与回归。
2. **薄应用、厚模块**：CLI 只做参数解析与编排；核心算法在独立库中并配单元测试。
3. **先正确、后快**：几何与 BA 先保证数值与鲁棒性，再针对热点做 profiling 优化。
4. **依赖最小化**：第三方库放在 `codes/third_party/`，用 **git submodule** 固定版本（不用 `FetchContent`）。

### 2.2 推荐目录结构

```
repo_root/
  codes/                    # CMake project root: C++ code, configs, datasets
    CMakeLists.txt
    build/                  # local build tree (gitignored)
    apps/                   # CLI entry points (thin)
    modules/
      math/                 # vectors, matrices, SO(3), small utilities
      io/                   # image read/write, scene I/O (JSON/binary)
      features/             # detectors, descriptors
      matching/             # nn search, ratio test, mutual check
      geometry/             # F/E/H, triangulation, PnP helpers
      sfm/                  # incremental bundler, tracks, BA wrapper
      mvs/                  # depth maps, fusion, photo-consistency
      surface/              # meshing, cleaning, optional marching cubes
      texturing/            # view selection, seam leveling, atlas export
      visualization/        # optional: debug overlays, mesh preview hooks
    tests/                  # unit + integration smoke
    configs/                # YAML/TOML/JSON templates per stage
    datasets/               # README only in repo; large data gitignored
  third_party/              # git submodules (Eigen, stb, json, googletest, …)
  docs/                     # ADRs, this roadmap, experiment notes
```

### 2.3 核心数据模型（建议以显式结构体/类表达）

| 概念 | 职责 |
|------|------|
| `Camera` | 内参 K、畸变系数、图像尺寸 |
| `View` | 单张图像路径、外参 R、t（或 Tcw）、关联特征索引 |
| `Feature` | 像素坐标、尺度、方向、描述子向量 |
| `Match` | (view_i, idx_i) ↔ (view_j, idx_j) + 分数 |
| `Track` | 跨多视图的同一 3D 点对应 2D 观测链 |
| `PoseGraph` / `Reconstruction` | 视图集合、相机位姿、稀疏点与观测图 |
| `SparsePointCloud` | 点坐标 + 颜色/可见视图列表 |
| `DepthMap` | 每像素深度 + 置信度/代价 |
| `Mesh` | 顶点、面、可选法线/UV |
| `TextureAtlas` | 纹理图 + 面片到 texel 的映射 |

### 2.4 统一流水线接口

- **阶段枚举**：例如 `Features` → `Matching` → `TwoViewGeometry` → `IncrementalSfM` → `MVS` → `Surface` → `Texturing`。
- **每阶段**：`StageInput`（路径或内存句柄）+ `StageConfig`（来自 `codes/configs/`）→ `StageOutput`（写入约定子目录，如 `out/sparse/`、`out/dense/`）。
- **可恢复执行**：检测已存在且校验通过的中间文件则跳过（带 `--force` 覆盖）。

### 2.5 构建与工程规范

- **CMake**：以 `codes/` 为工程根（`codes/CMakeLists.txt` 内 `project()`）；`add_subdirectory(modules/...)`、`add_subdirectory(apps)`、`add_subdirectory(tests)`；配置命令示例：`cmake -S codes -B codes/build`；对模块使用 `target_compile_features(... cxx_std_17)` 或课程一致的 C++11，团队统一即可。
- **构建类型**：日常开发 `RelWithDebInfo`；发布与 benchmark 用 `Release`。
- **测试**：GoogleTest 或 Catch2；几何模块对已知合成数据做解析解对比。
- **日志**：分级 `TRACE/DEBUG/INFO/WARN/ERROR`；关键阶段输出耗时与计数（特征数、匹配数、内点数、BA 迭代次数）。

### 2.6 端到端数据流（Mermaid）

```mermaid
flowchart LR
  inputImages[InputImages] --> featureStage[FeatureStage]
  featureStage --> matchStage[MatchStage]
  matchStage --> geoInit[GeometryInit]
  geoInit --> incrementalSfm[IncrementalSfm]
  incrementalSfm --> sparseCloud[SparseCloud]
  sparseCloud --> mvsStage[MvsStage]
  mvsStage --> denseCloud[DenseCloud]
  denseCloud --> surfaceStage[SurfaceStage]
  surfaceStage --> meshOut[MeshOut]
  meshOut --> texturingStage[TexturingStage]
  texturingStage --> texturedModel[TexturedModel]
```

---

## 3. 八次作业推进路线（对照参考 `task1/2/3/4/6/7/8` + 综合工程任务）

参考示例中无独立 **task5** 目录，因此将 **HW5** 定义为**工程化与鲁棒性**的综合里程碑；其余 HW 与 task 编号大致对应。

### 3.1 每次作业统一模板（建议在 `docs/homework/` 下按 HW 建短文档）

| 小节 | 内容 |
|------|------|
| 学习目标 | 算法目标 + 工程目标（可测试、可复现） |
| 必做范围 | 最小可用实现（MVP） |
| 可选挑战 | 精度、速度、鲁棒性或额外数据集 |
| 验收指标 | 定量（误差、内点率、重投影 RMSE）+ 定性（可视化） |
| 交付清单 | 代码分支/PR、配置文件、运行命令、结果截图或 PLY/OBJ |

---

#### HW1 ↔ `task1`：几何基础与特征匹配

- **目标**：针孔投影、归一化坐标；八点法求 F、秩约束；RANSAC-F；从 F 恢复相对位姿（含 cheirality）；特征检测/描述与匹配可视化。
- **必做 MVP**：合成或提供的 2D–2D 对应关系上跑通 F → 内点集 → 可视化对极线；真实图像上特征 + 匹配 + ratio test。
- **验收**：RANSAC 内点比例合理；对极线几何目视一致；单元测试覆盖 F 的约束残差。

---

#### HW2 ↔ `task2`：三角量测、位姿估计与 BA

- **目标**：线性三角化（DLT/SVD）；P3P 或 EPnP + RANSAC；LM 局部优化；小规模 BA（固定/滑动窗口可先简化）。
- **必做 MVP**：已知两相机位姿 + 匹配点 → 三角化 3D 点；已知 3D–2D → PnP；多视图重投影误差下降曲线可记录。
- **验收**：合成数据下位姿/点误差低于阈值；BA 后重投影 RMSE 下降。

---

#### HW3 ↔ `task3`：增量式 SfM

- **目标**：图像序列输入 → 特征与匹配 → 初始双视图 → 增量注册新视图 → 三角化扩展 tracks →（局部/全局）BA。
- **必做 MVP**：输出稀疏点云（如 PLY）与每相机外参文件（JSON 或文本）；与课程小数据集可跑通。
- **验收**：轨迹连续、无明显漂移（与同数据集参考结果或目测对比）；失败时有明确日志（基线过短、纯旋转等）。

---

#### HW4 ↔ `task4`：稠密 MVS / 深度图

- **目标**：基于稀疏 SfM 结果，单视图与多视图深度估计；深度转点云；简单融合或一致性过滤。
- **必做 MVP**：至少一种 photo-consistency 度量（NCC 或 SSD）；极线或已知极几何下的匹配搜索。
- **验收**：深度图无大面积空洞（在纹理丰富区域）；融合点云法线/密度合理。

---

#### HW5：综合工程任务（替代缺失的 task5）

- **目标**：把 HW1–HW4 串联为**一条可重复执行的 CLI 流水线**；配置分层；回归测试与性能基线。
- **必做 MVP**：
  - 统一 `codes/configs/default.*` 与各 stage 配置；
  - `--from-stage` / `--to-stage` 或等价子命令；
  - 最小集成测试（小图集 smoke，CI 可选）；
  - 简单计时与内存日志（或外部 `time`/Instruments 说明文档化）。
- **验收**：全新 clone 后按 README 一条命令跑通到稀疏或稠密；同一 commit 下两次运行输出一致（确定性参数与固定随机种子）。

---

#### HW6 ↔ `task6`：表面重建与网格清理

- **目标**：点云 → 三角网格（Delaunay/Poisson/Marching Cubes 任选其一作主线）；拓扑修复、去飞点、平滑或重网格的简化版。
- **必做 MVP**：PLY 进 → OBJ/PLY mesh 出；法线估计；基本 clean。
- **验收**：水密性或流形比例在可接受范围；渲染无严重自相交。

---

#### HW7 ↔ `task7`：纹理映射

- **目标**：三角面片视角选择（可先贪心 + 邻接平滑，再考虑 MRF）；UV 展开或简化的 per-face atlas；曝光接缝减弱（全局颜色或梯度域简化版）。
- **必做 MVP**：白模 + 多视图 → 带纹理 OBJ+MTL（或 glTF 二选一）。
- **验收**：接缝目视可接受；大平面无严重拉伸。

---

#### HW8 ↔ `task8`：可视化与展示

- **目标**：加载自身导出的 mesh/纹理；轨道相机、基础光照；可选 Web 端 three.js 或桌面 OpenGL。
- **必做 MVP**：能展示 HW7 输出；截图/录屏作为作业附件。
- **验收**：与重建主工程解耦编译（避免强耦合拖慢 CI）。

---

## 4. 风险与控制措施

| 风险 | 缓解 |
|------|------|
| 模块边界模糊导致无法单测 | 每模块对外 API 固定头文件；禁止跨层 include 实现细节 |
| 真实数据退化（弱纹理、重复纹理） | 多数据集配置；失败原因分类日志；退化检测（基线、条件数） |
| BA/MVS 慢或内存爆 | 先 profile 再优化；稀疏 Schur、关键帧子集、深度图降采样 |
| 纹理阶段返工 | HW3/4 起保留法线、可见性、面片–视图代价中间结果 |
| 数值不稳定 | 归一化八点法；RANSAC 阈值与内点模型文档化 |

---

## 5. 推荐实施节奏（可按周调整）

### 5.1 总览（里程碑表）

| 周次 | 焦点 | 产出 |
|------|------|------|
| 1–2 | 仓库骨架 + math/io + HW1 | 可编译、F+RANSAC+匹配 demo |
| 3–4 | geometry + sfm 核心 + HW2 | 三角化、PnP、小规模 BA |
| 5–7 | 完整增量 SfM + HW3 | 稀疏重建端到端 |
| 8–9 | mvs + HW4 | 深度与稠密点云 |
| 10 | HW5 | 流水线与测试基线 |
| 11–12 | surface + HW6 | 网格 |
| 13–14 | texturing + HW7 | 纹理模型 |
| 15 | visualization + HW8 | 展示与课程大作业整合 |

### 5.2 详细任务项（按阶段拆解）

下列条目可按实际进度合并或并行；**建议每条完成后在 PR/笔记中留下运行命令与关键指标**（内点率、重投影 RMSE、耗时等）。

#### 周 1–2：仓库骨架 + `math` / `io` + HW1

实现说明、命令行与验收清单见：**[`docs/hw1/week1_2_setup_and_hw1.md`](hw1/week1_2_setup_and_hw1.md)**；根目录 **[`README.md`](../README.md)** 提供一键构建与运行示例。

- **仓库与构建**
  - 顶层 `CMakeLists.txt`：`project()`、`CMAKE_CXX_STANDARD`、默认构建类型说明。
  - 目录落地：`codes/modules/math`、`codes/modules/io`（或设计报告中的等价命名）、`codes/apps/`、`codes/tests/`、`codes/configs/` 占位。
  - 至少一个可执行目标（如 `codes/apps/demo_hw1`）能链接 `math`/`io` 静态库并通过 CI/本地 `cmake --build`。
- **`math`**
  - 向量/矩阵类型约定（如 Eigen 封装或自有 thin wrapper）；齐次坐标、反对称矩阵 `[t]_×` 小工具函数。
  - 单元测试：小矩阵 SVD、归一化八点法所需的归一化变换构造（合成数据）。
- **`io`**
  - 图像读取（灰度/RGB）、路径与错误信息（英文日志）。
  - 可选：`correspondences.txt` 或等价 2D–2D 对应文件解析，供 F 与 RANSAC 测试。
- **HW1（几何与匹配）**
  - 针孔投影、像素 ↔ 归一化平面坐标；畸变接口可先 stub，文档注明 TODO。
  - 八点法估计 `F` + 秩 2 投影（SVD）；对极残差 \(x_2^\top F x_1\) 用于内点判定。
  - RANSAC-F：采样、模型、迭代次数与阈值写入 `codes/configs/`。
  - 从 `F` 恢复相对位姿 + cheirality（与课一致即可）；合成数据单测。
  - 特征：检测器/描述子任选一种跑通；匹配 + Lowe ratio test；可选可视化导出 PNG。
- **验收勾选**：`ctest` 或等价测试通过；真实/合成数据上 F 内点合理；对极几何或位姿在合成数据上正确。

#### 周 3–4：`geometry` + `sfm` 核心 + HW2

实现说明、构建命令与验收清单见：**[`docs/hw2/week3_4_hw2.md`](hw2/week3_4_hw2.md)**；根目录 [`README.md`](../README.md) 含 `demo_hw2` 运行示例。

- **`geometry`**
  - 线性三角化（DLT + SVD）；三角化点在相机前检验。
  - P3P 或 EPnP + RANSAC；输出 `R,t`（或 `Tcw`）与内点数统计。
  - 小规模 LM：单相机或固定结构的残差与雅可比（可先手写再对接优化库）。
- **`sfm`（为 HW3 铺垫）**
  - `Track` / 观测数据结构草图；重投影误差 \(\|u-\pi(K,R,t,X)\|\) 计算与日志。
  - 小规模 BA：固定相机数、固定点数或滑动窗口 MVP；迭代终止条件与残差曲线记录。
- **HW2**
  - 独立 demo：两视三角化 + 已知 3D–2D 的 PnP；多视图 BA 前后误差对比。
  - 单元测试：合成相机与点云，校验位姿/点误差阈值内。
- **验收勾选**：`ctest` 含 HW2 几何单测；`demo_hw2` 打印 BA 前后 RMS；PnP 在合成数据上误差在阈值内（见 HW2 文档）。

#### 周 5–7：增量式 SfM + HW3

- **数据流**
  - 多视图特征与匹配（可先全对或稀疏对）；建立 tracks（一致性过滤、最小视数）。
  - 初始对选择：匹配数、视差/基线启发式；退化情况（纯平面、纯旋转）检测与英文报错信息。
- **增量注册**
  - PnP 注册新视图；新点三角化；局部 BA 与周期性全局 BA（可先简化频率）。
- **持久化**
  - 稀疏点云导出（PLY）；相机参数 JSON/文本；中间结果目录约定（见设计报告 §2.4）。
- **验收勾选**：课程小序列跑通；轨迹连续；失败场景日志可读。

#### 周 8–9：MVS + HW4

- **深度**
  - 单参考视图 + 邻域视图的极线/扫描线搜索；NCC 或 SSD；winner-takes-all + 可选子像素细化。
  - 多视图深度融合或一致性过滤；深度图转点云（带颜色可选）。
- **性能与调试**
  - 降采样与 patch 尺寸配置；关键路径耗时日志。
- **验收勾选**：纹理丰富区域深度连续；融合点云无明显分层伪影（定性 + 简单统计如有效像素比例）。
- **当前实现状态（MVP）**：已在 `codes/modules/mvs/` 与 `codes/apps/run_hw4_real.cpp` 落地多视图 NCC 深度估计、置信度输出与几何一致性融合，并提供 `codes/configs/hw4_mvs.json`。

#### 周 10：HW5（工程化）

- **CLI**：`--from-stage` / `--to-stage` 或子命令；`--force` 覆盖中间结果。
- **配置**：分层 `codes/configs/default.*` + 各 stage 覆盖；随机种子可配置。
- **测试**：最小图集 smoke；可选 CI 文档。
- **验收勾选**：干净 clone + 一条命令跑到约定阶段；两次运行输出一致（固定种子与确定性路径）。

#### 周 11–12：`surface` + HW6

- 点云法线估计；网格算法主线（Delaunay / Poisson / Marching Cubes 选一）。
- Mesh clean：去飞点、孤立面片、非流形简单修复；导出 OBJ/PLY。
- **验收勾选**：网格可渲染；水密/流形比例在文档中记录目标与实测。

#### 周 13–14：`texturing` + HW7

- 面片–视图可见性与代价；视角选择（贪心 + 平滑或 MRF 简化版）。
- UV 或 atlas 策略；全局颜色或梯度域接缝减弱（可先简化版）。
- 导出 OBJ+MTL 或 glTF。
- **验收勾选**：大平面拉伸可接受；接缝目视评分记录在作业笔记。

#### 周 15：可视化 + HW8

- 与主库解耦的可视化 target 或独立小工程；加载自有 mesh/纹理。
- 轨道相机、基础光照；截图/录屏作为演示材料。
- **验收勾选**：演示路径写进 README；与重建输出格式版本对齐说明。

---

## 6. 文档维护建议

- 在 `docs/adr/` 记录重大设计决策（例如 BA 后端选型、是否引入 Ceres）。
- 每次作业合并后更新本文档「验收指标」表格中的实测数字，形成课程迭代档案。
- `docs/PROGRESS.md` 记录开发进度。

---

## 7. 参考路径索引（本仓库内）

- 课程总览：`overview.md`
- 分章讲义：`lectures/ch1.md` … `lectures/ch7.md`
- HW1 周记：`docs/hw1/week1_2_setup_and_hw1.md`
- HW2 周记：`docs/hw2/week3_4_hw2.md`
- 参考实现根：`ImageBasedModellingEdu/`
- 示例任务列表：`ImageBasedModellingEdu/examples/CMakeLists.txt`

---

*文档版本：初稿，与课程仓库 `image_based_3d_reconstruction` 同步维护。*
