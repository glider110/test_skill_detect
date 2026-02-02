// 参数与结果定义（按 skill 组织形式放在 impl/）
#pragma once

#include <memory>
#include <string>
#include <vector>
#include <sstream>
#include <iomanip>
#include <Eigen/Dense>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace perception {

// 简单障碍物检测参数
struct SimpleObstacleParams {
    // 调试参数
    bool enable_debug = false;
    std::string debug_dir = "./trace/simple_obstacle";
    
    // 检测策略
    std::string strategy = "default";  // default / fast / accurate
    
    // 预处理参数
    float voxel_size = 0.05f;          // 体素下采样尺寸（米）
    
    // ROI 参数
    float roi_min_x = -5.0f;           // ROI 最小 X（米）
    float roi_max_x = 5.0f;            // ROI 最大 X（米）
    float roi_min_y = -5.0f;           // ROI 最小 Y（米）
    float roi_max_y = 5.0f;            // ROI 最大 Y（米）
    float roi_min_z = 0.0f;            // ROI 最小 Z（米）
    float roi_max_z = 2.0f;            // ROI 最大 Z（米）
    
    // 障碍物检测参数
    float ground_height_threshold = 0.1f;  // 地面高度阈值（米）
    float min_obstacle_height = 0.15f;    // 最小障碍物高度（米）
    float cluster_tolerance = 0.2f;       // 聚类容差（米）
    int min_cluster_size = 50;            // 最小聚类点数
    int max_cluster_size = 50000;         // 最大聚类点数
    
    // 可选：从 YAML 加载参数
        std::string yaml_config_path;        // YAML 配置路径
    bool loadFromYaml(const std::string& path);
};

// 障碍物信息
struct ObstacleInfo {
    Eigen::Vector3f center{0, 0, 0};      // 障碍物中心点
    Eigen::Vector3f size{0, 0, 0};       // 障碍物尺寸（长宽高）
    float height = 0.0f;                  // 障碍物高度
    int point_count = 0;                  // 包含的点数
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;  // 障碍物点云
};

// 简单障碍物检测结果
struct SimpleObstacleResult {
    bool success = false;                 // 检测是否成功
    std::string error_message;            // 错误信息（如果失败）
    std::string strategy_used;            // 使用的策略
    
    // 检测结果
    std::vector<ObstacleInfo> obstacles;  // 检测到的障碍物列表
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud;  // 过滤后的点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr obstacle_cloud;  // 所有障碍物点云
    
    // 统计信息
    int input_point_count = 0;            // 输入点云数量
    int filtered_point_count = 0;         // 过滤后点云数量
    int obstacle_point_count = 0;         // 障碍物点云数量
    
    // 耗时统计
    struct Timing {
        double total_ms = 0.0;
        double preprocess_ms = 0.0;
        double roi_filter_ms = 0.0;
        double ground_removal_ms = 0.0;
        double clustering_ms = 0.0;
        double postprocess_ms = 0.0;
    } timing;
    
    std::string toString() const {
        std::stringstream ss;
        ss << "success=" << (success ? "true" : "false");
        if (!success) ss << ", error=" << error_message;
        ss << ", obstacles=" << obstacles.size();
        ss << ", strategy=" << strategy_used;
        ss << ", timing=" << std::fixed << std::setprecision(2) << timing.total_ms << "ms";
        return ss.str();
    }
};

}  // namespace perception
