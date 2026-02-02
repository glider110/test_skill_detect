# 新生成骨架模版（templates）

本文件夹按 **Skill 组织形式** 拆分：一个检测算法一个文件夹，参数在 impl，config 放可选 YAML。生成新算法时，可基于此处 **整目录** 或 **impl/** 下文件复制、重命名并填空实现。

## 目录结构（与 skill 约定一致）

```
templates/
├── README.md              # 本说明
├── config/                # 可选：默认 YAML
│   └── xxx_detect_params.yaml
├── impl/                  # 算法实现 + 参数定义
│   ├── xxx_detect_para.h  # 参数结构体（Params / Result）
│   ├── xxx_detect.h       # 检测器类声明
│   ├── xxx_detect.cpp     # 检测器实现
│   ├── debug_helper.h     # 【必选】调试辅助（ScopedTimer、RunId、saveCloud、saveDetectionLog）
│   ├── xxx_yaml_config_loader.h  # 【推荐】OpenCV FileStorage YAML 加载器（覆盖式读取）
│   └── xxx_yaml_config_loader.cpp
└── xxx_detect_test.cpp   # 【推荐】单元测试模版
```

## 使用方式

1. **整目录复制**：将 `templates/` 复制到目标模块下，重命名为 `你的算法_detection/`（如 `cliff_boundary_detection`）。
2. **重命名与填空**：
   - **必选**：`impl/xxx_detect_para.h`、`impl/xxx_detect.h`、`impl/xxx_detect.cpp`、`impl/debug_helper.h` 四件，复制并重命名（如 → `你的算法_detect_para.h` 等），补全 Params/Result 与 Pipeline 子步骤。
   - 若需从 YAML 加载参数，推荐直接使用已提供的 `impl/xxx_yaml_config_loader.h/.cpp`（OpenCV `cv::FileStorage`），并在 `params.yaml_config_path` 配置路径。
3. **config/**：可选保留或放入默认 `xxx_detect_params.yaml`，供 YAML 加载器或 init 使用。
4. **单元测试**：将 `xxx_detect_test.cpp` 复制到算法目录内，重命名并填空用例；在模块 CMake 中增加 `ctest_add_test`。

详细约定与检查清单见上一级 `perception_detection_algorithm.md`。

## 工程化小约定（强烈推荐）

- `detect()` 的返回值：表达“流程是否正常执行”（输入非法/初始化失败/关键步骤失败返回 false）。
- `result.success`：表达“业务上是否检测到目标/输出是否有效”（没目标通常也属于正常情况）。
- 参数优先级：上层传入 params 作为默认值；若 `params.yaml_config_path` 非空且 YAML 加载成功，则用 YAML 覆盖存在的 key。
