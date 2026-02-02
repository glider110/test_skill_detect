# 参考实现（references）

本文件夹存放三种现有检测算法的**完整实现副本**，供使用 **感知检测算法 Skill** 时作为**参考结构**对照，**不参与工程编译**。

## 目录结构

```
references/
├── README.md                           # 本说明
├── material_cart_detect_template.cpp   # 料车检测（perception，BaseDetectInterface）
├── pallet_recognizer_template.cpp      # 栈板识别（sros，Params/Result/timing）
└── robust_obstacle_detector_template.cpp # 鲁棒避障（algorithm，标定+地面分割）
```

## 使用方式

- 新建检测算法时，可对照上述三个文件中的 **Params/Result、init、Pipeline、Debug/Log** 等结构。
- **新算法骨架**应使用上一级目录的 `templates/` 下的模版生成；本文件夹仅作实现参考。
- 详细骨架说明与检查清单见 `perception_detection_algorithm.md`。
- 工程内真实源码路径见 skill 文档「六、参考文件速查 → 6.3 工程内源码路径」。
