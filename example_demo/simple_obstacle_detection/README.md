# 简单障碍物检测算法示例

这是一个基于 **感知检测算法开发 Skill** 生成的完整示例，展示了如何按照技能规范实现一个点云检测算法。

## 算法功能

本算法实现了一个简单的障碍物检测功能：
- 对输入点云进行体素下采样
- ROI（感兴趣区域）过滤
- 地面移除
- 基于欧几里得聚类的障碍物提取
- 计算障碍物的中心、尺寸、高度等信息

## 目录结构

```
simple_obstacle_detection/
├── README.md                          # 本说明文档
├── config/                            # 可选：默认 YAML 配置
│   └── simple_obstacle_detect_params.yaml
├── impl/                              # 算法实现 + 参数定义
│   ├── simple_obstacle_detect_para.h # 参数与结果结构体
│   ├── simple_obstacle_detect.h       # 检测器类声明
│   ├── simple_obstacle_detect.cpp     # 检测器实现
│   └── debug_helper.h                 # 调试辅助工具
└── simple_obstacle_detect_test.cpp    # 单元测试
```

## 六块骨架实现

按照技能规范，本算法实现了完整的六块骨架：

### 1. 参数 (Params)
- `SimpleObstacleParams`: 包含调试开关、ROI 范围、聚类参数等可配置项

### 2. 结果 (Result)
- `SimpleObstacleResult`: 包含检测成功标志、障碍物列表、点云统计、耗时信息等

### 3. 初始化 (Init)
- `init()`: 初始化参数、创建调试辅助工具

### 4. 输入 (Input)
- `detect()`: 接收点云指针作为输入

### 5. 主流程 (Pipeline)
- 预处理（体素下采样）
- ROI 过滤
- 地面移除
- 障碍物提取（聚类）
- 后处理（统计信息）

### 6. 调试与日志 (Debug/Log)
- 使用 `DebugHelper` 进行点云保存、日志记录
- 支持分阶段计时
- 可选的详细跟踪日志

## 使用示例

```cpp
#include "impl/simple_obstacle_detect.h"
#include "impl/simple_obstacle_detect_para.h"

using namespace perception;

// 1. 创建检测器并初始化
SimpleObstacleDetector detector;
SimpleObstacleParams params;
params.enable_debug = true;
params.voxel_size = 0.05f;
params.roi_min_x = -5.0f;
params.roi_max_x = 5.0f;
// ... 设置其他参数
detector.init(params);

// 2. 准备输入点云
pcl::PointCloud<pcl::PointXYZ>::Ptr input_cloud = ...;

// 3. 执行检测
SimpleObstacleResult result;
bool success = detector.detect(input_cloud, result);

// 4. 处理结果
if (success && result.success) {
    std::cout << "检测到 " << result.obstacles.size() << " 个障碍物\n";
    for (const auto& obstacle : result.obstacles) {
        std::cout << "障碍物中心: (" 
                  << obstacle.center.x() << ", "
                  << obstacle.center.y() << ", "
                  << obstacle.center.z() << ")\n";
        std::cout << "障碍物尺寸: " 
                  << obstacle.size.x() << " x "
                  << obstacle.size.y() << " x "
                  << obstacle.size.z() << "\n";
    }
}
```

## 参数说明

### 预处理参数
- `voxel_size`: 体素下采样尺寸（米），0 表示不下采样

### ROI 参数
- `roi_min_x/max_x`: X 方向范围（米）
- `roi_min_y/max_y`: Y 方向范围（米）
- `roi_min_z/max_z`: Z 方向范围（米）

### 障碍物检测参数
- `ground_height_threshold`: 地面高度阈值（米），低于此值的点被视为地面
- `min_obstacle_height`: 最小障碍物高度（米）
- `cluster_tolerance`: 聚类容差（米）
- `min_cluster_size`: 最小聚类点数
- `max_cluster_size`: 最大聚类点数

### 策略参数
- `strategy`: 检测策略
  - `"default"`: 使用标准参数
  - `"fast"`: 快速模式（更大的体素、更宽松的聚类）
  - `"accurate"`: 精确模式（更小的体素、更严格的聚类）

## 运行测试

```bash
# 编译测试（需要配置 CMake）
mkdir build && cd build
cmake ..
make

# 运行测试
ctest -R SimpleObstacleDetectorTest
```

## 与技能规范的对应关系

本示例严格按照 `.cursor/skills/detection_algorithm_skeleton/` 中的规范实现：

- ✅ 目录结构：一个算法一个文件夹，参数在 `impl/`，配置在 `config/`
- ✅ 必选文件：`para.h`、`.h`、`.cpp`、`debug_helper.h` 四件齐全
- ✅ 六块骨架：参数、结果、初始化、输入、主流程、调试日志全部实现
- ✅ Pipeline 约定：顺序执行、失败提前返回、耗时统计
- ✅ 调试工具：使用 `DebugHelper`、`RUN_STAGE` 宏、分阶段计时
- ✅ 单元测试：提供完整的测试用例

## 扩展建议

如需扩展本算法，可以：
1. 添加更复杂的地面估计算法（如 RANSAC 平面拟合）
2. 实现更高级的聚类算法（如 DBSCAN）
3. 添加障碍物分类功能
4. 实现 YAML 配置加载器（参考技能文档中的可选部分）
5. 添加障碍物跟踪功能

## 参考

- 技能文档：`.cursor/skills/detection_algorithm_skeleton/perception_detection_algorithm.md`
- 模板文件：`.cursor/skills/detection_algorithm_skeleton/templates/`
