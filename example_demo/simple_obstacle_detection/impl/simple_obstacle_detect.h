// 检测器类声明（按 skill 组织形式放在 impl/）
#pragma once

#include <memory>
#include <string>
#include <vector>
#include <sstream>
#include <chrono>
#include <iomanip>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/common/common.h>

#include "simple_obstacle_detect_para.h"
#include "debug_helper.h"

namespace perception {

using PointCloudPtr = pcl::PointCloud<pcl::PointXYZ>::Ptr;

class SimpleObstacleDetector {
public:
    using Ptr = std::shared_ptr<SimpleObstacleDetector>;

    struct DiagConfig {
        bool full_trace = false;
        bool save_all_clouds = false;
        int save_every_n = 1;
    } diag;

    SimpleObstacleDetector() = default;
    ~SimpleObstacleDetector() = default;

    bool init(const SimpleObstacleParams& params);
    bool detect(const PointCloudPtr& input_cloud, SimpleObstacleResult& result);

private:
    struct RunContext {
        std::string run_id;
        std::chrono::steady_clock::time_point start_time;
        std::vector<std::pair<std::string, double>> durations;
        std::vector<std::string> saved_paths;
        std::stringstream detailed_log;
        std::string input_summary;
    } current_run_;

    void resetRunContext();
    void addDuration(const std::string& stage, double ms);
    void saveCloud(const PointCloudPtr& cloud, const std::string& name);
    void finalizeRun(const SimpleObstacleResult& result);
    void setResultFailed(SimpleObstacleResult& result, const std::string& error_msg);

    // Pipeline 步骤
    bool preprocess(const PointCloudPtr& in, PointCloudPtr& out);
    bool filterROI(const PointCloudPtr& in, PointCloudPtr& out);
    bool removeGround(const PointCloudPtr& in, PointCloudPtr& out);
    bool extractObstacles(const PointCloudPtr& in, SimpleObstacleResult& result);
    bool postprocess(SimpleObstacleResult& result);

    // 核心算法策略
    bool core_default(const PointCloudPtr& in, SimpleObstacleResult& result);
    bool core_fast(const PointCloudPtr& in, SimpleObstacleResult& result);
    bool core_accurate(const PointCloudPtr& in, SimpleObstacleResult& result);

    // 辅助函数
    void computeObstacleInfo(const PointCloudPtr& cloud, ObstacleInfo& info);

#define RUN_STAGE(stage_name, func, ...) do { \
    bool stage_ok = false; \
    { \
        auto timer = DebugHelper::ScopedTimer(stage_name, [this](double ms){ addDuration(stage_name, ms); }); \
        if (diag.full_trace) current_run_.detailed_log << "\n[" << stage_name << "] 开始\n"; \
        stage_ok = func(__VA_ARGS__); \
        if (diag.full_trace) current_run_.detailed_log << "[" << stage_name << "] 结束 " \
            << std::fixed << std::setprecision(2) << timer.elapsed_ms() << " ms\n"; \
    } \
    if (!stage_ok) { \
        if (diag.full_trace) current_run_.detailed_log << "[" << stage_name << "] FAILED\n"; \
        return false; \
    } \
} while(0)

    SimpleObstacleParams params_;
    std::shared_ptr<DebugHelper> debug_helper_;
    PointCloudPtr cache_input_;
    SimpleObstacleResult last_result_;
    bool initialized_ = false;
    int detect_count_ = 0;
};

}  // namespace perception
