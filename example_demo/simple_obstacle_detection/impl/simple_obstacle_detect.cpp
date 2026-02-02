// 检测器实现（按 skill 组织形式放在 impl/）
#include "simple_obstacle_detect.h"
#include "simple_obstacle_yaml_config_loader.h"
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/common/common.h>
#include <glog/logging.h>

namespace perception {

bool SimpleObstacleDetector::init(const SimpleObstacleParams& params) {
    // 参数优先级约定：调用方传入 params 作为默认值；若 yaml_config_path 非空且加载成功，则用 YAML 覆盖存在的 key。
    params_ = params;
    if (!params_.yaml_config_path.empty()) {
        SimpleObstacleYamlConfigLoader loader(params_.yaml_config_path);
        if (loader.isConfigFileExists()) {
            if (!loader.loadParameters(&params_)) {
                LOG(WARNING) << "Failed to load YAML params, fallback to provided params. path="
                             << params_.yaml_config_path;
            }
        } else {
            LOG(WARNING) << "YAML config not found, fallback to provided params. path="
                         << params_.yaml_config_path;
        }
    }

    debug_helper_ = DebugHelper::create(params_.debug_dir);
    debug_helper_->setEnable(params_.enable_debug);
    initialized_ = true;
    return true;
}

bool SimpleObstacleDetector::detect(const PointCloudPtr& input_cloud, SimpleObstacleResult& result) {
    if (!initialized_) {
        setResultFailed(result, "Detector not initialized");
        return false;
    }

    if (!input_cloud || input_cloud->empty()) {
        setResultFailed(result, "Input cloud is empty");
        return false;
    }

    detect_count_++;
    if (diag.save_every_n > 1 && (detect_count_ % diag.save_every_n != 0)) {
        diag.full_trace = false;
    }

    resetRunContext();
    current_run_.run_id = debug_helper_->generateRunId();
    current_run_.start_time = std::chrono::steady_clock::now();
    current_run_.input_summary = "points: " + std::to_string(input_cloud->size());
    
    result = SimpleObstacleResult();
    result.input_point_count = input_cloud->size();
    result.strategy_used = params_.strategy;

    PointCloudPtr working = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

    // Pipeline: 预处理 → ROI 过滤 → 地面移除 → 障碍物提取 → 后处理
    RUN_STAGE("Preprocess", preprocess, input_cloud, working);
    RUN_STAGE("FilterROI", filterROI, working, working);
    RUN_STAGE("RemoveGround", removeGround, working, working);
    RUN_STAGE("ExtractObstacles", extractObstacles, working, result);
    RUN_STAGE("Postprocess", postprocess, result);

    // 计算总耗时
    double total_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - current_run_.start_time).count();
    result.timing.total_ms = total_ms;

    result.success = true;
    finalizeRun(result);
    last_result_ = result;
    return true;
}

void SimpleObstacleDetector::resetRunContext() {
    current_run_ = RunContext();
    current_run_.detailed_log << "=== SimpleObstacleDetector Trace ===\n";
}

void SimpleObstacleDetector::addDuration(const std::string& stage, double ms) {
    current_run_.durations.emplace_back(stage, ms);
}

void SimpleObstacleDetector::saveCloud(const PointCloudPtr& cloud, const std::string& name) {
    if (!diag.full_trace || !diag.save_all_clouds) return;
    if (debug_helper_->saveCloud(cloud, current_run_.run_id, name)) {
        std::string path = debug_helper_->makeFullPath(current_run_.run_id, name);
        current_run_.saved_paths.push_back(path);
    }
}

void SimpleObstacleDetector::setResultFailed(SimpleObstacleResult& result, const std::string& error_msg) {
    result.success = false;
    result.error_message = error_msg;
    if (diag.full_trace) {
        current_run_.detailed_log << "ERROR: " << error_msg << "\n";
    }
}

void SimpleObstacleDetector::finalizeRun(const SimpleObstacleResult& result) {
    double total_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - current_run_.start_time).count();

    std::stringstream& log = current_run_.detailed_log;
    log << "Run ID: " << current_run_.run_id << "\n";
    log << "Input: " << current_run_.input_summary << "\n";
    log << "Output: " << result.toString() << "\n";
    log << "Total time: " << std::fixed << std::setprecision(2) << total_ms << " ms\n\n";
    log << "Stage timings:\n";
    for (auto& [name, ms] : current_run_.durations) {
        log << "  " << std::left << std::setw(20) << name << ": "
            << std::right << std::setw(8) << std::fixed << std::setprecision(2) << ms << " ms\n";
    }
    if (!current_run_.saved_paths.empty()) {
        log << "\nSaved intermediate clouds:\n";
        for (const auto& p : current_run_.saved_paths) log << "  " << p << "\n";
    }

    if (diag.full_trace) {
        debug_helper_->saveDetectionLog(log.str(), "SimpleObstacleDetector", current_run_.run_id);
    }
}

bool SimpleObstacleDetector::preprocess(const PointCloudPtr& in, PointCloudPtr& out) {
    if (params_.voxel_size > 0.0f) {
        pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
        voxel_filter.setInputCloud(in);
        voxel_filter.setLeafSize(params_.voxel_size, params_.voxel_size, params_.voxel_size);
        voxel_filter.filter(*out);
    } else {
        *out = *in;
    }
    saveCloud(out, "01_preprocessed");
    return true;
}

bool SimpleObstacleDetector::filterROI(const PointCloudPtr& in, PointCloudPtr& out) {
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(in);
    
    // X 方向过滤
    pass.setFilterFieldName("x");
    pass.setFilterLimits(params_.roi_min_x, params_.roi_max_x);
    PointCloudPtr temp = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pass.filter(*temp);
    
    // Y 方向过滤
    pass.setInputCloud(temp);
    pass.setFilterFieldName("y");
    pass.setFilterLimits(params_.roi_min_y, params_.roi_max_y);
    temp = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pass.filter(*temp);
    
    // Z 方向过滤
    pass.setInputCloud(temp);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(params_.roi_min_z, params_.roi_max_z);
    pass.filter(*out);
    
    saveCloud(out, "02_roi_filtered");
    return true;
}

bool SimpleObstacleDetector::removeGround(const PointCloudPtr& in, PointCloudPtr& out) {
    // 简单的地面移除：移除 Z 坐标低于阈值的点
    out = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    for (const auto& pt : in->points) {
        if (pt.z > params_.ground_height_threshold) {
            out->push_back(pt);
        }
    }
    out->width = out->size();
    out->height = 1;
    out->is_dense = false;
    
    saveCloud(out, "03_ground_removed");
    return true;
}

bool SimpleObstacleDetector::extractObstacles(const PointCloudPtr& in, SimpleObstacleResult& result) {
    if (in->empty()) {
        return true;  // 没有点，返回成功但障碍物列表为空
    }

    // 使用欧几里得聚类提取障碍物
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(in);

    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(params_.cluster_tolerance);
    ec.setMinClusterSize(params_.min_cluster_size);
    ec.setMaxClusterSize(params_.max_cluster_size);
    ec.setSearchMethod(tree);
    ec.setInputCloud(in);
    ec.extract(cluster_indices);

    result.obstacles.clear();
    result.obstacle_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

    for (size_t i = 0; i < cluster_indices.size(); ++i) {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cluster_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        for (const auto& idx : cluster_indices[i].indices) {
            cluster_cloud->push_back((*in)[idx]);
            result.obstacle_cloud->push_back((*in)[idx]);
        }
        cluster_cloud->width = cluster_cloud->size();
        cluster_cloud->height = 1;
        cluster_cloud->is_dense = false;

        ObstacleInfo info;
        computeObstacleInfo(cluster_cloud, info);
        result.obstacles.push_back(info);
    }

    result.obstacle_point_count = result.obstacle_cloud->size();
    saveCloud(result.obstacle_cloud, "04_obstacles");
    return true;
}

bool SimpleObstacleDetector::postprocess(SimpleObstacleResult& result) {
    result.filtered_point_count = result.obstacle_cloud ? result.obstacle_cloud->size() : 0;
    result.filtered_cloud = result.obstacle_cloud;  // 使用障碍物点云作为过滤后的点云
    
    // 更新耗时统计
    for (const auto& [name, ms] : current_run_.durations) {
        if (name == "Preprocess") result.timing.preprocess_ms = ms;
        else if (name == "FilterROI") result.timing.roi_filter_ms = ms;
        else if (name == "RemoveGround") result.timing.ground_removal_ms = ms;
        else if (name == "ExtractObstacles") result.timing.clustering_ms = ms;
        else if (name == "Postprocess") result.timing.postprocess_ms = ms;
    }
    
    saveCloud(result.filtered_cloud, "99_final");
    return true;
}

void SimpleObstacleDetector::computeObstacleInfo(const PointCloudPtr& cloud, ObstacleInfo& info) {
    if (cloud->empty()) {
        return;
    }

    // 计算边界框
    pcl::PointXYZ min_pt, max_pt;
    pcl::getMinMax3D(*cloud, min_pt, max_pt);

    // 中心点
    info.center = Eigen::Vector3f(
        (min_pt.x + max_pt.x) / 2.0f,
        (min_pt.y + max_pt.y) / 2.0f,
        (min_pt.z + max_pt.z) / 2.0f
    );

    // 尺寸
    info.size = Eigen::Vector3f(
        max_pt.x - min_pt.x,
        max_pt.y - min_pt.y,
        max_pt.z - min_pt.z
    );

    // 高度
    info.height = max_pt.z - min_pt.z;

    // 点数
    info.point_count = cloud->size();

    // 点云
    info.cloud = cloud;
}

bool SimpleObstacleDetector::core_default(const PointCloudPtr& in, SimpleObstacleResult& result) {
    // 默认策略：使用标准参数
    return extractObstacles(in, result);
}

bool SimpleObstacleDetector::core_fast(const PointCloudPtr& in, SimpleObstacleResult& result) {
    // 快速策略：增大体素尺寸，减小聚类容差
    SimpleObstacleParams fast_params = params_;
    fast_params.voxel_size = params_.voxel_size * 2.0f;
    fast_params.cluster_tolerance = params_.cluster_tolerance * 1.5f;
    fast_params.min_cluster_size = params_.min_cluster_size / 2;
    
    // 临时使用快速参数
    auto old_params = params_;
    params_ = fast_params;
    bool ret = extractObstacles(in, result);
    params_ = old_params;
    return ret;
}

bool SimpleObstacleDetector::core_accurate(const PointCloudPtr& in, SimpleObstacleResult& result) {
    // 精确策略：减小体素尺寸，更严格的聚类
    SimpleObstacleParams accurate_params = params_;
    accurate_params.voxel_size = params_.voxel_size * 0.5f;
    accurate_params.cluster_tolerance = params_.cluster_tolerance * 0.7f;
    accurate_params.min_cluster_size = params_.min_cluster_size * 2;
    
    // 临时使用精确参数
    auto old_params = params_;
    params_ = accurate_params;
    bool ret = extractObstacles(in, result);
    params_ = old_params;
    return ret;
}

}  // namespace perception
