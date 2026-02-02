// 参数与结果定义（按 skill 组织形式放在 impl/）
#pragma once

#include <memory>
#include <string>
#include <Eigen/Dense>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace perception {

struct XxxParams {
    bool enable_debug = false;
    std::string debug_dir = "./trace/xxx";
    std::string strategy = "default";  // default / fast / accurate / v2 ...

    // 你的业务参数
    float voxel_size = 0.05f;
    // ...

    bool loadFromYaml(const std::string& path);  // 可选：自己实现或使用 xxx_yaml_config_loader
};

struct XxxResult {
    bool success = false;
    float confidence = 0.0f;
    std::string strategy_used;

    // 你的业务输出（随意定义）
    Eigen::Vector3f position{0, 0, 0};
    float yaw_rad = 0.0f;
    Eigen::Vector3f size{0, 0, 0};

    pcl::PointCloud<pcl::PointXYZ>::Ptr final_cloud;

    struct Timing {
        double total_ms = 0;
        double preprocess_ms = 0;
        double core_ms = 0;
        double post_ms = 0;
    } timing;

    std::string toString() const;  // 自己实现
};

}  // namespace perception
