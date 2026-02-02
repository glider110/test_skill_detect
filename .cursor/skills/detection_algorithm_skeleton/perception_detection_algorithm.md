# 感知检测算法开发 Skill

本 Skill 从项目内 **料车检测**、**栈板识别**、**鲁棒避障检测** 三个算法中抽象出通用骨架，便于快速扩展新的点云/感知检测算法。

**本 Skill 目录结构：**

- **`references/`** — 参考实现：三种现有算法的完整实现副本，用于对照 Params/Result、Pipeline、调试等结构（不参与编译）。
- **`templates/`** — 新生成骨架模版：`xxx_detector.h`、`debug_helper.h` 等，生成新算法时复制、重命名并填空实现。

---

## 〇、检测算法的组织形式

**约定：一个检测算法一个检测文件夹；参数定义放在 impl 里；config 放默认 YAML（可选）；算法以 .cpp + .h 形式提供。**
推荐目录结构（参考 `modules/point_cloud_process/algorithm/cliff_boundary_detection`）：

```
xxx_detection/                    # 一个检测算法一个文件夹
├── config/                       # 【可选】默认 YAML 等
│   └── xxx_detect_params.yaml
├── impl/                         # 算法实现 + 参数定义
│   ├── xxx_detect_para.h        # 【必选】参数结构体（Params / Result 等）
│   ├── xxx_detect.h             # 【必选】检测器类声明
│   ├── xxx_detect.cpp           # 【必选】检测器实现
│   ├── debug_helper.h           # 【必选】调试辅助（ScopedTimer、RunId、saveCloud、saveDetectionLog）
│   ├── xxx_yaml_config_loader.h # 【可选】YAML 配置加载器声明
│   ├── xxx_yaml_config_loader.cpp # 【可选】YAML 配置加载器实现
├── xxx_detect_test.cpp          # 【推荐】单元测试
└── ...
```

| 内容 | 必选/可选 | 说明 |
| **impl/xxx_detect_para.h** | **必选** | 参数与结果结构体（Params、Result 等）。 |
| **impl/xxx_detect.h** | **必选** | 检测器类声明。 |
| **impl/xxx_detect.cpp** | **必选** | 检测器实现，符合六块骨架。 |
| **config/** | 可选 | 存放默认 YAML（如 `xxx_detect_params.yaml`），供 init 或加载默认值使用。 |
| **impl/debug_helper.h** | **必选** | 调试辅助：ScopedTimer、RunId、saveCloud、saveDetectionLog。 |
| **impl/xxx_yaml_config_loader.h/.cpp** | 可选 | YAML 配置加载器，从 config 或指定路径加载参数。 |
| **xxx_detect_test.cpp** | 推荐 | 单元测试，与 impl 同级。 |
- **参数**：定义在 `impl/xxx_detect_para.h`，由模块 para 或 YAML 注入，算法内只读 `params_`。
- **算法**：按 **.h + .cpp** 分离，便于编译与单测；如需向后兼容，可在原位置保留一层薄封装头文件（仅 `#include` 新 impl 头文件）。

若算法需要从 YAML 文件加载默认/覆盖参数，可在 **impl/** 下增加 **YAML 配置加载器**（.h + .cpp），结构参考 `modules/perception/lib-src/src/detectors/material_cart_detection/impl/opencv_yaml_config_loader.*`：

| 文件 | 职责 |
|------|------|
| `impl/xxx_yaml_config_loader.h` | 加载器类声明：构造时传入 YAML 路径；`loadParameters(XxxParamsPtr)`；`isConfigFileExists()`；`getConfigFilePath()`；内部可按参数组拆 `loadXxxParams(params, node)`，并用 `getValueOrDefault(node, key, default)` 安全读节点。 |
| `impl/xxx_yaml_config_loader.cpp` | 实现：用 OpenCV `cv::FileStorage`（或其它 YAML 库）打开文件，按段（如 `sensor_installation`、`roi`、`debug`）读入并填充 `params`；缺省键用默认值；可对模板 `getValueOrDefault` 做显式实例化（float/double/int/bool/uint8_t 等）。 |

**接口约定（可选）：**

- 构造函数：`explicit XxxYamlConfigLoader(const std::string& config_file_path);`
- 在检测器 `init()` 中：若提供 YAML 路径则先 `XxxYamlConfigLoader loader(path); if (loader.loadParameters(params_)) { ... }`，否则使用模块 para 或代码默认值。

参考实现：`material_cart_detection/impl/opencv_yaml_config_loader.h`、`opencv_yaml_config_loader.cpp`。

---

## 一、算法结构抽象（六块骨架）

| 模块 | 职责 | 参考实现 |
|------|------|----------|
| **1. 参数 (Params)** | 可配置项：ROI、滤波、阈值、调试开关等，建议 `struct` + `shared_ptr` | `CartDetetPara`、`PalletDetectionParams`、`RobustObstacleDetector::setParams` |
| **2. 结果 (Result)** | 检测是否成功、位姿/几何、点云、耗时等，建议 `struct` + `shared_ptr` | `DetectResultInfo`、`PalletDetectionResult`、`sros::StdPoints` |
| **3. 初始化 (Init)** | 构造/`init`：分配 params/result、中间点云、滤波器、日志目录 | 各算法 `Constructor` + `init()` / `initParams()` |
| **4. 输入 (Input)** | 设置输入：点云 Ptr 或传感器原始数据 | `set_input_points`、`detectPallet(cloud)`、`detect(StereoPoints)` |
| **5. 主流程 (Pipeline)** | 多步骤串联，每步失败可提前返回并写结果 | `process_pipline_ykk`、`detectPallet` 内 transform→ROI→cluster、`detect` 内 downsample→calib→extract |
| **6. 调试与日志 (Debug/Log)** | 调试开关、日志缓冲、点云保存、带时间戳文件名 | `logAndCapture`、`savePointCloudDebug`、`saveDetectionLogs`、`generateTimestampedFilename` |

---

## 二、推荐文件与类骨架

直接参考本 Skill 下的 **`templates/`** 目录：

| 文件 | 必选/可选 | 用途 |
|------|-----------|------|
| `templates/impl/xxx_detect_para.h` | **必选** | 参数与结果：XxxParams、XxxResult |
| `templates/impl/xxx_detect.h` | **必选** | 检测器类声明与 RUN_STAGE 宏 |
| `templates/impl/xxx_detect.cpp` | **必选** | 检测器实现骨架：init、detect、preprocess、coreAlgorithm、postprocess |
| `templates/impl/debug_helper.h` | **必选** | 调试辅助：ScopedTimer、RunId、saveCloud、saveDetectionLog |
| `templates/config/xxx_detect_params.yaml` | 可选 | 默认 YAML 示例 |
| `templates/README.md` | — | 使用方式：整目录或 impl 复制 → 重命名 → 填空实现 |

---

## 三、主流程 (Pipeline) 约定

1. **顺序**：输入校验 → 预处理 → ROI/裁剪 → 特征/子目标提取 → 几何/位姿计算 → 写 result。
2. **失败**：任一步失败时调用 `setResultFailed()`（或等价），写日志后 `return`，不继续后续步骤。
3. **耗时**：可选对每一步打时间戳，写入 `result_->timing_stats["step_name"]` 和 `result_->total_time`（参考 `PalletRecognizer`）。
4. **可扩展**：新算法只需实现/替换 `preProcessPointCloud`、`extractRoiOrFeature`、`computePoseAndResult` 等子函数，主流程骨架不变。

---

## 四、调试与日志约定

- **开关**：`enable_debug_`、可选 `enable_console_output_`、`enable_pointcloud_save_`。
- **目录**：`debug_output_dir_`，调试时创建目录（如 `std::filesystem::create_directories`）。
- **日志**：`logAndCapture(message, level)`：同时写 glog/控制台（按开关）并 push 到 `log_buffer_`。
- **点云**：`savePointCloudDebug(cloud, name, format)`：仅当 `enable_pointcloud_save_` 时保存，命名可带序号/时间戳。
- **文件名**：`generateTimestampedFilename(base_name)` 生成带时间戳的文件名，避免覆盖。
- **落盘**：`saveDetectionLogs(result)` 将本次 `log_buffer_` 与 result 摘要写入 `current_log_filename_`。
- **debug_helper（必选）**：采用模版 `templates/impl/debug_helper.h`，提供 `DebugHelper::ScopedTimer`、`generateRunId()`、`saveCloud()`、`saveDetectionLog()` 等，与 `RUN_STAGE` 宏配合做分阶段计时与落盘。

参考：`material_cart_detect.cpp` 中 `logAndCapture`、`savePointCloudDebug`、`saveDetectionLogs`；`pallet_recognizer.cpp` 中 `redirectLogToFile`、`saveDetectionLogs`；模版 `templates/impl/debug_helper.h`。

---

## 五、参数与结果接入（与 SROS 规则一致）

- **参数来源**：若算法在 `point_cloud_process` 或 `perception` 下被调用，参数应由 **模块级 para** 传入（如 `oba_para_` → sensor → 算法），不在算法内部直接 `Settings::getInstance()`。算法只读传入的 `params_`/`XxxDetectionParams_Ptr`。
- **config 表**：新增项需在 `config.csv` 与模块 `updateParaLoop` 中维护，见 `.cursor/rules/sros.mdc`。
- **YAML（可选）**：若需从 YAML 加载参数，在 `init` 中调用 **YAML 配置加载器**（见上文「可选：读取 YAML 配置的接口」），用 `xxx_yaml_config_loader.h/.cpp` 将文件内容填充到 `params_`；参考 `material_cart_detection/impl/opencv_yaml_config_loader.*`。

---

## 六、参考文件速查

本 Skill 目录下有两类文件：

- **`references/`**：三种现有算法的完整实现副本，仅作**参考**对照（不参与工程编译）。
- **`templates/`**：新生成算法时的**骨架模版**（复制、重命名后填空实现）。

### 6.1 参考实现（`references/`）

对照以下实现中的 Params/Result、init、Pipeline、Debug/Log 等结构：

| 文件 | 对应算法 | 说明 |
|------|----------|------|
| `references/material_cart_detect_template.cpp` | 料车检测 | 继承 BaseDetectInterface，process_pipline_ykk，ROI→双轮→把手/底盘→平面→边界点→位姿 |
| `references/pallet_recognizer_template.cpp` | 栈板识别 | transform→ROI→detectPalletFromClusters，timing_stats，三墩/两墩验证 |
| `references/robust_obstacle_detector_template.cpp` | 鲁棒避障 | 标定+下采样→地面估计→障碍物提取→聚类→高度过滤，输出 StdPoints |

### 6.2 新生成骨架模版（`templates/`）

生成新算法时基于此处文件复制并填空：

| 文件 | 必选/可选 | 用途 |
|------|-----------|------|
| `templates/impl/xxx_detect_para.h` | **必选** | 参数与结果结构体 |
| `templates/impl/xxx_detect.h`、`xxx_detect.cpp` | **必选** | 检测器声明与实现骨架 |
| `templates/impl/debug_helper.h` | **必选** | 调试辅助 |
| `templates/config/xxx_detect_params.yaml` | 可选 | 默认 YAML 示例 |

使用方式：按 skill 组织形式，将 `templates/` 整目录或 `impl/` 复制到目标模块 → 重命名（Xxx → 你的算法名）→ 实现 Params/Result 与 Pipeline 子步骤；**必选**至少包含 para.h、.h、.cpp、debug_helper.h 四件；详见 `templates/README.md`。

---

## 八、工程化约定（推荐）

### detect() 返回值 vs Result.success

- `detect()` 返回 `bool`：建议表示**流程是否正常执行**。
	- 返回 `false`：初始化失败、输入无效、内部异常/关键步骤失败等（需要上层关注/告警）。
	- 返回 `true`：流程正常跑完。
- `result.success`：建议表示**业务上是否检测成功/输出是否有效**。
	- `true`：检测到目标/输出有效。
	- `false`：没检测到目标或结果不满足阈值（通常不是异常）。

这能避免上层把“未检测到目标”误当成“算法异常”。

### YAML 参数优先级（OpenCV FileStorage 推荐）

推荐优先级：

1. 上层传入/模块 para（作为默认值）
2. 若 `params.yaml_config_path` 非空且加载成功：**仅覆盖 YAML 中存在的 key**（覆盖式加载）

模板提供了 OpenCV FileStorage 的 YAML Loader：`templates/impl/xxx_yaml_config_loader.h/.cpp`。

### Debug/Trace 行为（避免副作用）

- `params.enable_debug` 控制“是否允许落盘/输出调试”。
- `diag.full_trace/save_all_clouds/save_every_n` 只影响**本次运行的 trace 行为**。
- `save_every_n` 不应修改 `diag.full_trace` 本身（避免跑一次后把 full_trace 永久关掉）；建议用一个内部变量（如 `enable_trace_this_run_`）来控制本次是否 trace。

### 6.3 工程内源码路径（组织形式：一算法一文件夹，config + impl）

| 算法 | 路径 |
|------|------|
| 料车检测 | `modules/perception/lib-src/src/detectors/material_cart_detection/`（config/ + impl/ 内 para、detect、**opencv_yaml_config_loader.h/.cpp**） |
| 悬崖边界检测 | `modules/point_cloud_process/algorithm/cliff_boundary_detection/`（impl/ 内 cliff_boundary_detect_para.h + .h、.cpp；config/ 可选 yaml） |
| 栈板识别 | `modules/point_cloud_process/algorithm/pallet_recognizer.cpp/.h` |
| 鲁棒避障 | `modules/point_cloud_process/algorithm/robust_obstacle_detector.cpp/.h` |

---

## 七、新算法检查清单

- [ ] 定义 `XxxDetectionParams` 与 `XxxDetectionResult`（含 `is_detected`、必要几何/点云）。
- [ ] 实现 `init` / `initParams`，分配 params、result、中间点云。
- [ ] 实现 `clearIntermediateData`，在每次 `detect` 开头调用。
- [ ] 主入口 `detect()` 按顺序调用：预处理 → ROI/特征 → 几何/位姿 → 写 result；任一步失败则 `setResultFailed()` 并 return。
- [ ] 可选：各步骤计时写入 `result_->timing_stats` 和 `result_->total_time`。
- [ ] 实现 `logAndCapture`、`savePointCloudDebug`（可选）、`generateTimestampedFilename`、`saveDetectionLogs`（调试时）。
- [ ] 参数从模块 para 或 YAML 注入，不在算法内直接读 config。
- [ ] 若需对接现有接口：实现 `detect(void*, DetectResult&, DetectionParams)` 或对外 `detect(cloud)` 并转成上述骨架流程。

按此骨架扩展时，只需替换“算法特有”的 Params 字段、Result 字段和 Pipeline 中的子步骤实现即可快速迭代新检测算法。
