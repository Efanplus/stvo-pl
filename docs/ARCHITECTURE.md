# PL-StVO 算法架构文档

> 基于点线特征融合的双目视觉里程计系统  
> 论文: *Robust Stereo Visual Odometry through a Probabilistic Combination of Points and Line Segments* (ICRA 2016)

---

## 1. 系统总览

PL-StVO 是一个基于**点特征 (ORB)** 和**线段特征 (LSD/FLD + LBD)** 的双目视觉里程计系统。系统逐帧处理已校正的立体图像对，通过特征检测、立体匹配、帧间跟踪和位姿优化，估计相机在 SE(3) 空间中的 6-DoF 运动。

### 1.1 核心数据流

```
┌──────────────────────────────────────────────────────────────────────────────────┐
│                            PL-StVO 主处理流水线                                   │
│                                                                                  │
│  ┌─────────────┐    ┌──────────────┐    ┌────────────────┐    ┌───────────────┐  │
│  │   Dataset    │    │ StereoFrame  │    │StereoFrameHdlr│    │    输出       │   │
│  │             │    │              │    │                │    │              │   │
│  │ 加载图像    │───>│ 特征提取     │───>│ 帧间跟踪       │───>│ 位姿 T_fw    │   │
│  │ 立体校正    │    │ 立体匹配     │    │ 位姿优化       │    │ 协方差 DT_cov│   │
│  │             │    │ 三角化       │    │ 外点剔除       │    │              │   │
│  └──────┬──────┘    └──────┬───────┘    └───────┬────────┘    └───────────────┘  │
│         │                  │                     │                                │
│         v                  v                     v                                │
│  PinholeStereoCamera  GridStructure/        auxiliar.h                            │
│  (相机模型)           matching              (李群数学)                              │
│                       (空间索引匹配)                                                │
└──────────────────────────────────────────────────────────────────────────────────┘
```

### 1.2 帧处理时序

```
Frame 0 (初始化):
  Dataset.nextFrame() → img_l, img_r (已校正)
  StereoFrameHandler.initialize()
    └─ StereoFrame.extractStereoFeatures()
         ├─ detectStereoPoints()   [ORB检测 + 网格立体匹配 + 三角化]
         └─ detectStereoLineSegments()  [LSD检测 + LBD描述 + 网格立体匹配 + 三角化]

Frame N (跟踪):
  Dataset.nextFrame() → img_l, img_r
  StereoFrameHandler.insertStereoPair()
    ├─ StereoFrame.extractStereoFeatures()  (同上)
    └─ f2fTracking()
         ├─ matchF2FPoints()  [BFMatcher + Lowe's ratio test + 双向验证]
         └─ matchF2FLines()   [BFMatcher + ratio test + 双向验证]
  StereoFrameHandler.optimizePose()
    ├─ 第1轮: gaussNewtonOptimization()  [5 次迭代]
    ├─ removeOutliers()                  [MAD-based 外点剔除]
    └─ 第2轮: gaussNewtonOptimization()  [10 次迭代精化]
  StereoFrameHandler.updateFrame()
    └─ 自适应 FAST 阈值调整
```

---

## 2. 模块详细分析

### 2.1 相机模型模块 (PinholeStereoCamera)

**文件:** `include/pinholeStereoCamera.h`, `src/pinholeStereoCamera.cpp`

**职责:** 封装水平配置双目针孔相机模型，提供图像校正和 2D/3D 投影操作。

**核心功能:**

| 操作 | 方法 | 数学公式 |
|------|------|----------|
| 图像校正 | `rectifyImagesLR()` | 预计算 remap 查找表 + `cv::remap()` 双线性插值 |
| 3D反投影 | `backProjection(u,v,disp)` | `Z=b*fx/disp, X=Z*(u-cx)/fx, Y=Z*(v-cy)/fy` |
| 2D投影 | `projection(P)` | `u=fx*X/Z+cx, v=fy*Y/Z+cy` |

**多数据集兼容性:**
- **KITTI 格式:** 单组内参 `cam_fx/fy/cx/cy`，数据已校正
- **EuRoC/Falcon 格式:** 左右相机独立标定 `Kl, Kr, Dl, Dr, R, t`，通过 `cv::stereoRectify()` 计算校正参数
- **鱼眼支持:** 检测 `dtype` 字段，使用 `cv::fisheye::initUndistortRectifyMap()`

### 2.2 数据集模块 (Dataset)

**文件:** `include/dataset.h`, `src/dataset.cpp`

**职责:** 抽象不同数据集的图像加载逻辑，提供统一的帧迭代接口。

**关键流程:**
1. 解析 `dataset_params.yaml` 获取图像子目录路径
2. 正则表达式 `^[^0-9]*([0-9]+\.?+[0-9]*)[^0-9]*\.[a-z]{3,4}$` 过滤有效图像文件
3. 按文件名中的数字部分排序（支持 KITTI 序号和 EuRoC 纳秒时间戳）
4. 支持 `offset`, `step`, `nmax` 灵活抽帧
5. `nextFrame()` 加载图像并自动调用 `rectifyImagesLR()` 完成校正

**设计要点:** 图像校正在 Dataset 层完成，确保下游所有模块拿到的都是已校正图像——这是线段特征正确工作的前提。

### 2.3 立体特征模块 (StereoFeatures)

**文件:** `include/stereoFeatures.h`, `src/stereoFeatures.cpp`

**职责:** 定义点特征 (`PointFeature`) 和线段特征 (`LineFeature`) 的数据结构。

**PointFeature 核心字段:**

| 字段 | 含义 |
|------|------|
| `pl` / `pl_obs` | 前一帧 / 当前帧的 2D 像素坐标 |
| `P` | 三角化后的 3D 点（相机坐标系） |
| `disp` | 立体视差 |
| `sigma2` | 金字塔层级权重: `1 / (scale^level)^2` |
| `inlier` | 内外点标志 |

**LineFeature 核心字段:**

| 字段 | 含义 |
|------|------|
| `spl`/`epl`, `spl_obs`/`epl_obs` | 前一帧 / 当前帧的线段起止点 2D 坐标 |
| `sP`/`eP` | 起止点的 3D 坐标 |
| `le` / `le_obs` | 前一帧 / 当前帧的齐次直线方程 (归一化) |
| `sdisp`/`edisp` | 起止点的立体视差 |

**数据流理解:** `pl`/`P` 存储前一帧信息，`pl_obs`/`le_obs` 存储当前帧观测。优化目标是找到变换 DT，使前一帧 3D 点经 DT 变换投影后与 `*_obs` 吻合。

### 2.4 立体帧模块 (StereoFrame)

**文件:** `include/stereoFrame.h`, `src/stereoFrame.cpp`

**职责:** 单帧特征提取与立体匹配的完整处理流水线。

#### 2.4.1 点特征流水线

```
左图 ─── ORB.detectAndCompute() ───> points_l + pdesc_l ──┐
                                                           ├── matchStereoPoints() ──> stereo_pt[]
右图 ─── ORB.detectAndCompute() ───> points_r + pdesc_r ──┘
```

**匹配策略 (基于网格加速):**
1. 右图关键点填入 `GridStructure` (48x64 网格)
2. 搜索窗口: **仅向左** `w = (matchingSWs, 0), (0, 0)` — 利用极线约束
3. 对候选集执行 Hamming 距离计算 + Lowe's ratio test
4. 极线约束验证: `|y_l - y_r| <= maxDistEpip`
5. 最小视差检查: `disp >= minDisp`
6. `backProjection(u, v, disp)` 三角化

#### 2.4.2 线段特征流水线

```
左图 ─── LSD/FLD + LBD ───> lines_l + ldesc_l ──┐
                                                   ├── matchStereoLines() ──> stereo_ls[]
右图 ─── LSD/FLD + LBD ───> lines_r + ldesc_r ──┘
```

**LSD 检测器:** 基于梯度方向聚合的亚像素精度线段检测，返回 `KeyLine` 格式，按 response 排序取前 N 条。

**FLD 检测器 (备选):** 快速线段检测器，按长度排序后转换为 `KeyLine` 格式。

**LBD 描述子:** Line Binary Descriptor，二进制线段描述子，与 ORB 类似使用 Hamming 距离。

**线段立体匹配额外约束:**
- **方向一致性:** `|dot(dir_l, dir_r)| >= lineSimTh` (余弦相似度)
- **端点重投影:** 将右图线段端点插值到与左图端点相同的 y 坐标
- **重叠度检查:** `lineSegmentOverlapStereo() >= stereoOverlapTh`
- **视差一致性:** `min(disp_s, disp_e) / max(disp_s, disp_e) >= lsMinDispRatio`
- **非水平线约束:** `|y_start - y_end| > lineHorizTh`

### 2.5 帧处理器模块 (StereoFrameHandler)

**文件:** `include/stereoFrameHandler.h`, `src/stereoFrameHandler.cpp`

**职责:** 视觉里程计的核心调度器，负责帧间跟踪、位姿优化、自适应参数管理。

#### 2.5.1 帧间特征跟踪 (f2fTracking)

使用 `BFMatcher` + **Lowe's ratio test** + **双向一致性验证** 进行帧间描述子匹配。

```
prev_frame.pdesc_l ←→ curr_frame.pdesc_l   (点: Hamming + NNR)
prev_frame.ldesc_l ←→ curr_frame.ldesc_l   (线: Hamming + NNR)
```

**设计选择:** 帧间匹配使用暴力匹配（非网格），因为帧间位移方向不可预知，不像立体匹配有严格极线约束。

#### 2.5.2 位姿优化 (optimizePose)

**优化变量:** 6-DoF SE(3) 增量变换 DT，用 6 维李代数参数化 `[tx, ty, tz, wx, wy, wz]`

**两阶段优化策略:**

| 阶段 | 方法 | 迭代次数 | 说明 |
|------|------|----------|------|
| 第1轮 | Gauss-Newton | max_iters (5) | 使用全部匹配特征 |
| 外点剔除 | MAD-based | — | `threshold = inlier_k * MAD_stdv` |
| 第2轮 | Gauss-Newton | max_iters_ref (10) | 仅使用内点精化 |

若第1轮解质量差，退化为鲁棒 Gauss-Newton (自适应残差尺度)。

#### 2.5.3 代价函数与 Jacobian

**点特征残差:**

```
err_pt = ||projection(R*P + t) - p_obs||    (L2 范数重投影误差)
```

**线段特征残差:**

```
err_ls = ||[l_obs^T * projection(R*sP+t),  l_obs^T * projection(R*eP+t)]||
         (投影端点到当前帧观测直线的距离)
```

**Jacobian (解析推导):**
对于点: `J = d(||err||)/d(xi)`, 其中 `xi ∈ se(3)`，利用链式法则通过投影函数和 SE(3) 作用展开。

对于线段: 类似结构，但使用起点和终点的加权组合，并乘以线段重叠度权重。

**鲁棒核函数:** Cauchy (Lorentzian): `w(r) = 1 / (1 + r^2)`

**Hessian 与更新:**
```
H = Σ w_i * J_i * J_i^T     (Gauss-Newton 近似)
g = Σ w_i * J_i * r_i
DT_inc = H^{-1} * g         (ColPivHouseholderQR 分解)
DT = DT * inv(exp(DT_inc))  (SE(3) 流形上右乘更新)
```

**协方差估计:** `DT_cov = H^{-1}` (Fisher 信息矩阵之逆)

#### 2.5.4 自适应 FAST 阈值

根据优化结果和内点数动态调整 ORB 的 FAST 阈值:
- 误差大 / 内点少 → 降低阈值（检测更多特征）
- 内点多 → 提高阈值（减少计算量）

#### 2.5.5 关键帧判断 (SLAM 接口)

基于信息论的关键帧选择策略:
```
entropy = 3(1+log(2π)) + 0.5*log(det(cov_prevKF_currF))
entropy_ratio = entropy_curr / entropy_first_prevKF
```
当 `entropy_ratio < min_entropy_ratio` 或几何距离超过阈值时，插入新关键帧。

### 2.6 特征匹配模块 (matching / featureMatching)

**文件:** `include/matching.h`, `src/matching.cpp`, `src/featureMatching.cpp`

**三层匹配策略:**

| 策略 | 方法 | 使用场景 |
|------|------|----------|
| 暴力匹配 | `matchNNR()` / `match()` via BFMatcher | 帧间跟踪 |
| 网格加速 (点) | `matchGrid()` 点版本 | 立体匹配 |
| 网格加速 (线) | `matchGrid()` 线版本 + 方向过滤 | 立体匹配 |

**自定义 Hamming 距离:** 基于 Stanford 并行位计数的 256-bit 快速 Hamming 距离，避免 BFMatcher 对象开销。

### 2.7 网格结构模块 (GridStructure / LineIterator)

**文件:** `include/gridStructure.h`, `src/gridStructure.cpp`, `include/lineIterator.h`, `src/lineIterator.cpp`

**GridStructure (48×64 网格):**
- `at(x, y)` — 向单元格注册特征索引
- `get(x, y, window)` — 窗口查询候选集 (返回 `unordered_set` 自动去重)

**GridWindow 非对称设计:**
- 立体匹配: `width=(matchingSWs, 0), height=(0,0)` — 仅向左搜索（极线约束）
- 帧间匹配: 暂未使用网格

**LineIterator:** 基于 Bresenham 算法将线段离散化为网格坐标序列，使线段特征能被填入多个网格单元。

### 2.8 数学工具模块 (auxiliar)

**文件:** `include/auxiliar.h`, `src/auxiliar.cpp`

#### SO(3) 操作

| 函数 | 操作 | 数学 |
|------|------|------|
| `skew(v)` | hat 运算 | `v → [v]_×` |
| `skewcoords(M)` | vee 运算 | `[v]_× → v` |
| `fast_skewexp(v)` | 指数映射 | `R = I + [n]_× sin θ + [n]_×² (1-cos θ)` (Rodrigues) |
| `skewlog(R)` | 对数映射 | `[w]_× = θ(R-R^T) / (2 sin θ)` |

#### SE(3) 操作

| 函数 | 操作 | 说明 |
|------|------|------|
| `expmap_se3(x)` | SE(3)指数映射 | 含 SO(3) 左雅可比矩阵 V 计算 |
| `logmap_se3(T)` | SE(3)对数映射 | 含 V^{-1} 求解 |
| `inverse_se3(T)` | SE(3)求逆 | `[R^T, -R^T*t]`, 利用正交性 |
| `adjoint_se3(T)` | 伴随表示 | 6×6 矩阵 `Ad_T = [R, [t]_×R; 0, R]` |

#### 协方差传播

| 函数 | 操作 |
|------|------|
| `uncTinv_se3(T, covT)` | 逆变换协方差: `Cov(T^{-1}) = Ad_{T^{-1}} * Cov(T) * Ad_{T^{-1}}^T` |
| `unccomp_se3(T1, covT1, covTinc)` | 变换组合协方差: `Cov(T2) = Cov(T1) + Ad_{T1} * Cov(Tinc) * Ad_{T1}^T` |

#### 鲁棒统计

| 函数 | 功能 |
|------|------|
| `vector_stdv_mad()` | MAD 鲁棒标准差估计 (σ = 1.4826 × MAD) |
| `vector_mean_stdv_mad()` | 鲁棒均值 + 标准差（修剪均值） |
| `robustWeightCauchy(r)` | Cauchy M-estimator 权重: `1/(1+r²)` |

#### 对数映射 Jacobian

`der_logarithm_map(T)` — 计算 `∂log(T)/∂T`，6×12 解析雅可比矩阵，是位姿优化中链式法则的关键环节。

### 2.9 配置模块 (Config)

**文件:** `include/config.h`, `src/config.cpp`

**设计模式:** 单例 (Singleton)，通过 `Config::loadFromFile(yaml_path)` 加载参数。

**参数分类:**

| 类别 | 关键参数 |
|------|----------|
| 功能开关 | `has_points`, `has_lines`, `lr_in_parallel`, `pl_in_parallel`, `adaptative_fast`, `use_motion_model` |
| ORB检测 | `orb_nfeatures(1200)`, `orb_nlevels(4)`, `orb_fast_th(20)` |
| LSD检测 | `lsd_nfeatures(300)`, `lsd_scale(1.2)`, `lsd_sigma_scale(0.6)` |
| 点匹配 | `max_dist_epip(1.0)`, `min_disp(1.0)`, `min_ratio_12_p(0.9)` |
| 线匹配 | `line_sim_th(0.75)`, `stereo_overlap_th(0.75)`, `ls_min_disp_ratio(0.7)` |
| 优化 | `max_iters(5)`, `max_iters_ref(10)`, `inlier_k(4.0)`, `min_features(10)` |
| 关键帧 | `min_entropy_ratio(0.85)`, `max_kf_t_dist(5.0)`, `max_kf_r_dist(15.0)` |

### 2.10 可视化模块 (sceneRepresentation)

**文件:** `include/sceneRepresentation.h`, `src/sceneRepresentation.cpp`

**条件编译:** `#ifdef HAS_MRPT`，可选模块，不影响核心算法。

**功能:** 基于 MRPT 库的 3D 实时可视化，包括:
- 相机轨迹（估计 + Ground Truth + 对比）
- 特征点云和线段的 3D 渲染
- 位姿协方差椭球
- 当前帧图像叠加、统计文本
- 键盘交互控制显示/隐藏

**接口模式:** Setter 注入 → `updateScene()` 触发渲染。纯观察者角色，不反馈数据到 VO 管线。

---

## 3. 模块依赖关系图

```
                    ┌──────────────────┐
                    │   Config (单例)   │
                    │  YAML 参数管理    │
                    └────────┬─────────┘
                             │ (全局参数访问)
                             │
    ┌────────────────────────┼────────────────────────┐
    │                        │                        │
    v                        v                        v
┌──────────────┐   ┌──────────────────┐   ┌──────────────────────┐
│PinholeStereoCam│  │    auxiliar      │   │   matching / Grid    │
│相机模型        │  │  李群数学工具    │   │   特征匹配引擎       │
│K,b,fx,fy,cx,cy│  │  exp/log SE(3)   │   │   BFMatcher + Grid   │
│投影/反投影     │  │  协方差传播      │   │   Hamming + NNR      │
│图像校正        │  │  鲁棒统计/权重   │   │   LineIterator       │
└───────┬────────┘  └───────┬──────────┘   └──────────┬───────────┘
        │                   │                          │
        v                   v                          v
┌───────────────┐   ┌──────────────────────────────────────────┐
│    Dataset    │   │             StereoFrame                   │
│  帧迭代器     │──>│  点: ORB检测 → 网格立体匹配 → 三角化     │
│  已校正图像   │   │  线: LSD+LBD → 网格立体匹配 → 三角化     │
└───────────────┘   └──────────────────┬───────────────────────┘
                                       │
                                       v
                    ┌──────────────────────────────────────────┐
                    │         StereoFrameHandler                │
                    │  帧间跟踪 (BFMatcher + ratio test)        │
                    │  位姿优化 (Gauss-Newton on SE(3))         │
                    │  外点剔除 (MAD-based)                     │
                    │  自适应参数 / 关键帧判断                    │
                    └──────────────────┬───────────────────────┘
                                       │
                                       v
                    ┌──────────────────────────────────────────┐
                    │         sceneRepresentation (可选)         │
                    │  3D可视化 (MRPT)                          │
                    │  轨迹 / 特征 / 协方差椭球 / 图像叠加       │
                    └──────────────────────────────────────────┘
```

---

## 4. 关键算法细节

### 4.1 位姿优化目标函数

$$\min_{T \in SE(3)} \sum_{i \in \text{pts}} w_i^{pt} \| \pi(T \cdot P_i) - p_i^{obs} \| + \sum_{j \in \text{lines}} w_j^{ls} \| [l_j^{obs,T} \pi(T \cdot sP_j),\  l_j^{obs,T} \pi(T \cdot eP_j)] \|$$

其中:
- $\pi(\cdot)$ 为针孔投影函数
- $w_i^{pt} = \text{Cauchy}(r_i) \cdot \sigma_i^2$ (Cauchy 核 + 金字塔权重)
- $w_j^{ls} = \text{Cauchy}(r_j) \cdot \sigma_j^2 \cdot \text{overlap}_j$ (增加线段重叠度权重)

### 4.2 SE(3) 更新策略

```
DT_inc = H^{-1} * g                     (求解增量, 6维李代数向量)
DT = DT * inverse_se3(expmap_se3(DT_inc))  (SE(3) 流形右乘更新)
```

### 4.3 外点剔除策略

基于 MAD (Median Absolute Deviation) 的鲁棒统计:
```
σ_MAD = 1.4826 × median(|r_i - median(r)|)
内点阈值 = inlier_k × σ_MAD
```
对点和线分别独立估计 σ_MAD 并剔除外点。

### 4.4 网格加速匹配

**复杂度优化:**
- 暴力匹配: O(N × M) 描述子距离计算
- 网格匹配: O(N × k)，其中 k 为窗口内平均候选数，k << M

**立体匹配窗口:** `(matchingSWs, 0), (0, 0)` — 利用极线约束将搜索空间压缩为一维条带。

**线段匹配:** 通过 Bresenham 离散化将线段注册到多个网格单元，双端点查询取并集，并增加方向余弦过滤。

---

## 5. 并行化策略

系统使用 `std::async` (C++11) 实现细粒度并行:

| 并行选项 | 配置参数 | 并行内容 |
|----------|----------|----------|
| 左右图并行 | `lr_in_parallel` | 左右图特征检测同时进行 |
| 点线并行 | `pl_in_parallel` | 点特征和线特征检测同时进行 |
| 匹配方向并行 | `best_lr_matches` + `lr_in_parallel` | 正向和反向 NNR 匹配同时进行 |

---

## 6. 配置文件体系

```
config/
├── config/
│   ├── config.yaml          # 默认配置 (通用)
│   ├── config_kitti.yaml    # KITTI 数据集优化参数
│   ├── config_euroc.yaml    # EuRoC 数据集优化参数
│   ├── config_fast.yaml     # 快速模式 (减少特征数)
│   ├── config_full.yaml     # 完整模式 (详细注释)
│   └── config_reduced.yaml  # 精简模式 (仅核心参数)
├── dataset_params/
│   ├── kitti00-02.yaml      # KITTI 00-02 相机参数
│   ├── euroc_params.yaml    # EuRoC 相机参数
│   └── ...
├── scene_config.ini         # MRPT 可视化配置
└── aux/                     # 图例图片
```

---

## 7. 第三方库依赖

| 库 | 版本要求 | 用途 | 必需 |
|----|----------|------|------|
| OpenCV | 3.x | 图像处理、ORB检测、图像校正 | 是 |
| Eigen3 | 3.x | 矩阵运算、李群操作 | 是 |
| Boost | — | filesystem, regex, thread | 是 |
| yaml-cpp | — | 配置文件解析 | 是 |
| MRPT | — | 3D可视化 | 否 (仅可视化) |
| line_descriptor (修改版) | 内置 | LSD检测 + LBD描述子 | 是 (3rdparty/) |

---

## 8. 已知问题与注意事项

1. **`angDiff_d()` 函数 bug:** 第二个条件使用了 `PI`（弧度）而非 `180.0`（度），与度数语义不一致
2. **`logarithm_map_so3()` 退化:** 旋转角接近 180° 时 `sin(θ)→0` 导致分母趋零，缺少特殊处理
3. **`expmap_se3()` 小角度近似:** `θ<1e-6` 时直接令 `V=I`，更精确做法应使用泰勒展开
4. **MRPT 兼容性:** 较新版本 MRPT 存在 API 变动，推荐使用 commit `0c3d605c3cbf5f2ffb8137089e43ebdae5a55de3`
