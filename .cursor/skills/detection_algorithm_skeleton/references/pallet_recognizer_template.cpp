/*
 * @Author: AI Assistant
 * @Description: 栈板识别算法实现
 */

#include "pallet_recognizer.h"
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/ply_io.h>
#include <pcl/kdtree/kdtree.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/extract_clusters.h>

#include <glog/logging.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>

namespace sros {

PalletRecognizer::PalletRecognizer() {
    // 初始化默认参数
    params_ = std::make_shared<PalletDetectionParams>();

    // 初始化结果
    last_result_ = std::make_shared<PalletDetectionResult>();
    last_result_->pallet_points =
        pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
    last_result_->filled_pallet_points =
        pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);

    // 初始化当前检测结果
    result = std::make_shared<PalletDetectionResult>();
    result->pallet_points = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
    result->filled_pallet_points =
        pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);

    // 初始化栈板分析相关成员变量
    left_boundary_points_ = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
    right_boundary_points_ =
        pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
    filled_pallet_points_ = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);

    // 初始化时间统计相关成员变量
    start_time_ = std::chrono::high_resolution_clock::now();
    step_start_times_.clear();

    // 初始化6DOF变换矩阵为单位矩阵
    transform_matrix_ = Eigen::Affine3f::Identity();

    // 初始化日志捕获相关成员变量
    log_buffer_.clear();
    current_log_filename_ = "";

    // 初始化控制台输出标志
    enable_console_output_ = true;

    // 初始化PCL滤波器参数
    voxel_filter_.setLeafSize(params_->voxel_leaf_size, params_->voxel_leaf_size,
                              params_->voxel_leaf_size);
    outlier_filter_.setMeanK(params_->outlier_mean_k);
    outlier_filter_.setStddevMulThresh(params_->outlier_stddev_multiplier);

    logAndCapture("PalletRecognizer initialized successfully", "INFO");
    std::string default_roi_msg =
        "Default ROI: X[" + std::to_string(params_->roi_x_min) + ", " +
        std::to_string(params_->roi_x_max) + "], Y[" + std::to_string(params_->roi_y_min) + ", " +
        std::to_string(params_->roi_y_max) + "], Z[" + std::to_string(params_->roi_z_min) + ", " +
        std::to_string(params_->roi_z_max) + "]";
    logAndCapture(default_roi_msg, "INFO");
}

PalletRecognizer::~PalletRecognizer() { logAndCapture("PalletRecognizer destroyed", "INFO"); }

void PalletRecognizer::setDebugMode(bool enable, const std::string &debug_output_dir) {
    enable_debug_ = enable;
    debug_output_dir_ = debug_output_dir;

    if (enable_debug_) {
        // 创建调试输出目录
        std::filesystem::create_directories(debug_output_dir_);
        logAndCapture("Debug mode enabled. Output directory: " + debug_output_dir_, "INFO");
    } else {
        logAndCapture("Debug mode disabled", "INFO");
    }
}

void PalletRecognizer::setConsoleOutput(bool enable) {
    enable_console_output_ = enable;
    logAndCapture("Console output " + std::string(enable ? "enabled" : "disabled"), "INFO");
}

void PalletRecognizer::redirectLogToFile() {
    if (!enable_debug_) {
        return;  // 只有在调试模式下才重定向LOG
    }

    // 生成LOG文件名
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << debug_output_dir_ + "/glog_" << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S")
       << ".log";
    std::string log_filename = ss.str();

    // 重定向glog输出到文件
    FLAGS_log_dir = debug_output_dir_;
    FLAGS_logtostderr = false;      // 不输出到stderr
    FLAGS_alsologtostderr = false;  // 不同时输出到stderr
    FLAGS_log_prefix = true;        // 添加时间戳前缀

    logAndCapture("LOG output redirected to: " + log_filename, "INFO");
}

void PalletRecognizer::initParams(const PalletDetectionParams_Ptr &params) {
    if (params) {
        params_ = params;

        // 更新聚类参数
        cluster_extractor_.setClusterTolerance(params_->cluster_tolerance);
        cluster_extractor_.setMinClusterSize(params_->min_cluster_size);
        cluster_extractor_.setMaxClusterSize(params_->max_cluster_size);

        // 更新预处理参数
        voxel_filter_.setLeafSize(params_->voxel_leaf_size, params_->voxel_leaf_size,
                                  params_->voxel_leaf_size);
        outlier_filter_.setMeanK(params_->outlier_mean_k);
        outlier_filter_.setStddevMulThresh(params_->outlier_stddev_multiplier);

        // 更新6DOF变换
        setTransform6DOF(params_->transform_6dof);

        logAndCapture("PalletRecognizer parameters updated", "INFO");
        std::string roi_msg =
            "Updated ROI: X[" + std::to_string(params_->roi_x_min) + ", " +
            std::to_string(params_->roi_x_max) + "], Y[" + std::to_string(params_->roi_y_min) +
            ", " + std::to_string(params_->roi_y_max) + "], Z[" +
            std::to_string(params_->roi_z_min) + ", " + std::to_string(params_->roi_z_max) + "]";
        logAndCapture(roi_msg, "INFO");
    }
}

PalletDetectionResult_Ptr PalletRecognizer::detectPallet(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &input_points) {
    logAndCapture("===============start detectPallet===================", "INFO");

    if (!input_points || input_points->empty()) {
        logAndCapture("Input point cloud is empty or null", "WARNING");
        last_result_->is_detected = false;
        return last_result_;
    }

    // 开始总体时间统计
    start_time_ = std::chrono::high_resolution_clock::now();

    // 准备日志捕获
    if (enable_debug_) {
        log_buffer_.clear();
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        std::stringstream ss;
        ss << debug_output_dir_ + "/detection_log_"
           << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S") << ".txt";
        current_log_filename_ = ss.str();

        // 重定向LOG输出到文件
        redirectLogToFile();

        // 添加开始标记到日志缓冲区
        log_buffer_.push_back("=============== 栈板检测日志开始 ===============");
        log_buffer_.push_back("检测开始时间: " + std::string(std::ctime(&time_t)));
        log_buffer_.push_back("");
    }

    logAndCapture(
        "Starting pallet detection with " + std::to_string(input_points->size()) + " points",
        "INFO");

    // 调试模式：保存输入点云
    if (enable_debug_) {
        std::string debug_filename =
            debug_output_dir_ + "/" + generateTimestampedFilename("00_input_points.ply");
        savePointCloudToPLY(debug_filename, input_points);
        logAndCapture("Debug: Saved input point cloud to " + debug_filename, "INFO");
    }

    try {
        // 步骤1: 点云坐标变换 - 6DOF变换
        step_start_times_["transform"] = std::chrono::high_resolution_clock::now();
        pcl::PointCloud<pcl::PointXYZ>::Ptr transformed_points = transformPointCloud(input_points);
        auto transform_end = std::chrono::high_resolution_clock::now();
        auto transform_duration = std::chrono::duration_cast<std::chrono::microseconds>(
            transform_end - step_start_times_["transform"]);
        std::string transform_msg =
            "Point cloud transformed, points: " + std::to_string(transformed_points->size()) +
            " (耗时: " + std::to_string(transform_duration.count() / 1000.0) + " ms)";
        logAndCapture(transform_msg, "INFO");

        // 步骤2: 选择感兴趣ROI区域
        step_start_times_["roi"] = std::chrono::high_resolution_clock::now();
        pcl::PointCloud<pcl::PointXYZ>::Ptr roi_points = extractROI(transformed_points);
        auto roi_end = std::chrono::high_resolution_clock::now();
        auto roi_duration = std::chrono::duration_cast<std::chrono::microseconds>(
            roi_end - step_start_times_["roi"]);
        std::string roi_msg = "ROI extracted, points: " + std::to_string(roi_points->size()) +
                              " (耗时: " + std::to_string(roi_duration.count() / 1000.0) + " ms)";
        logAndCapture(roi_msg, "INFO");

        // 步骤3: 点云聚类和栈板筛选
        step_start_times_["cluster"] = std::chrono::high_resolution_clock::now();
        PalletDetectionResult_Ptr result = detectPalletFromClusters(roi_points);
        auto cluster_end = std::chrono::high_resolution_clock::now();
        auto cluster_duration = std::chrono::duration_cast<std::chrono::microseconds>(
            cluster_end - step_start_times_["cluster"]);
        std::string cluster_msg = "detectPalletFromClusters completed (耗时: " +
                                  std::to_string(cluster_duration.count() / 1000.0) + " ms)";
        logAndCapture(cluster_msg, "INFO");

        // 保存结果
        last_result_ = result;

        // 计算总耗时
        auto total_end = std::chrono::high_resolution_clock::now();
        auto total_duration =
            std::chrono::duration_cast<std::chrono::microseconds>(total_end - start_time_);
        result->total_time = total_duration.count() / 1000.0;  // 转换为毫秒

        // 保存各步骤耗时统计
        result->timing_stats["transform"] = transform_duration.count() / 1000.0;
        result->timing_stats["roi"] = roi_duration.count() / 1000.0;
        result->timing_stats["cluster"] = cluster_duration.count() / 1000.0;
        logAndCapture("===============end detectPallet===================", "INFO");

        if (result->is_detected) {
            logAndCapture("pallet detected successfully at position: ", "INFO");
        } else {
            logAndCapture("No pallet detected", "INFO");
        }

        // 调试模式：保存检测日志
        if (enable_debug_) {
            saveDetectionLogs(result);
        }

        return result;

    } catch (const std::exception &e) {
        logAndCapture("Error during pallet detection: " + std::string(e.what()), "ERROR");
        last_result_->is_detected = false;

        // 调试模式：保存错误日志
        if (enable_debug_) {
            saveDetectionLogs(last_result_);
        }

        return last_result_;
    }
}

// 生成带时间戳的文件名
std::string PalletRecognizer::generateTimestampedFilename(const std::string &base_filename) {
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;

    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%H%M%S") << "_" << std::setfill('0')
       << std::setw(3) << ms.count() << "_" << base_filename;

    return ss.str();
}

void PalletRecognizer::setROI(const Eigen::Vector3f &min_point, const Eigen::Vector3f &max_point) {
    // 更新ROI参数
    params_->roi_x_min = min_point[0];
    params_->roi_x_max = max_point[0];
    params_->roi_y_min = min_point[1];
    params_->roi_y_max = max_point[1];
    params_->roi_z_min = min_point[2];
    params_->roi_z_max = max_point[2];

    std::string roi_update_msg =
        "ROI parameters updated: [" + std::to_string(min_point[0]) + ", " +
        std::to_string(min_point[1]) + ", " + std::to_string(min_point[2]) + "] to [" +
        std::to_string(max_point[0]) + ", " + std::to_string(max_point[1]) + ", " +
        std::to_string(max_point[2]) + "]";
    logAndCapture(roi_update_msg, "INFO");
    std::string roi_dim_msg =
        "ROI dimensions: X[" + std::to_string(params_->roi_x_min) + ", " +
        std::to_string(params_->roi_x_max) + "], Y[" + std::to_string(params_->roi_y_min) + ", " +
        std::to_string(params_->roi_y_max) + "], Z[" + std::to_string(params_->roi_z_min) + ", " +
        std::to_string(params_->roi_z_max) + "]";
    logAndCapture(roi_dim_msg, "INFO");
}

// 6DOF变换设置函数
void PalletRecognizer::setTransform6DOF(const Transform6DOF &transform) {
    params_->transform_6dof = transform;

    // 构建变换矩阵
    transform_matrix_ = Eigen::Affine3f::Identity();
    transform_matrix_.translation() = transform.translation;
    transform_matrix_.linear() = transform.quaternion.toRotationMatrix();
}

void PalletRecognizer::setTransform6DOF(const Eigen::Vector3f &translation,
                                        const Eigen::Vector3f &rotation) {
    Transform6DOF transform;
    transform.translation = translation;
    transform.rotation = rotation;
    transform.updateQuaternion();
    setTransform6DOF(transform);
}

void PalletRecognizer::setTransform6DOF(const Eigen::Vector3f &translation,
                                        const Eigen::Quaternionf &quaternion) {
    Transform6DOF transform;
    transform.translation = translation;
    transform.quaternion = quaternion;
    transform.updateEulerAngles();
    setTransform6DOF(transform);
}

void PalletRecognizer::setTransform6DOFDegrees(const Eigen::Vector3f &translation,
                                               const Eigen::Vector3f &rotation_degrees) {
    Transform6DOF transform;
    transform.translation = translation;
    transform.setRotationDegrees(rotation_degrees);  // 自动转换为弧度
    setTransform6DOF(transform);
}

pcl::PointCloud<pcl::PointXYZ>::Ptr PalletRecognizer::transformPointCloud(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &input_points) {
    if (!input_points || input_points->empty()) {
        return pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
    }

    // 应用6DOF变换
    pcl::PointCloud<pcl::PointXYZ>::Ptr transformed_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::transformPointCloud(*input_points, *transformed_cloud, transform_matrix_);

    // 调试模式：保存变换后的点云
    if (enable_debug_) {
        std::string debug_filename =
            debug_output_dir_ + "/" + generateTimestampedFilename("01_transformed_points.ply");
        savePointCloudToPLY(debug_filename, transformed_cloud);
        logAndCapture("Debug: Saved transformed point cloud to " + debug_filename, "INFO");
    }

    return transformed_cloud;
}

// 点云文件读取接口实现
bool PalletRecognizer::loadPointCloudFromFile(const std::string &filename,
                                              pcl::PointCloud<pcl::PointXYZ>::Ptr &points) {
    if (!params_->enable_file_io) {
        logAndCapture("File I/O is disabled", "WARNING");
        return false;
    }

    if (!fileExists(filename)) {
        logAndCapture("File does not exist: " + filename, "ERROR");
        return false;
    }

    std::string extension = getFileExtension(filename);

    if (extension == "txt") {
        return loadPointCloudFromTXT(filename, points);
    } else if (extension == "ply") {
        return loadPointCloudFromPLY(filename, points);
    } else {
        logAndCapture("Unsupported file format: " + extension +
                          ". Only TXT and PLY formats are currently supported.",
                      "ERROR");
        return false;
    }
}

bool PalletRecognizer::loadPointCloudFromTXT(const std::string &filename,
                                             pcl::PointCloud<pcl::PointXYZ>::Ptr &points) {
    if (!points) {
        points = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
    }
    points->clear();

    std::ifstream file(filename);

    if (!file.is_open()) {
        logAndCapture("Failed to open TXT file: " + filename, "ERROR");
        return false;
    }

    std::string line;
    int line_count = 0;

    while (std::getline(file, line)) {
        line_count++;
        std::istringstream iss(line);
        float x, y, z;

        if (iss >> x >> y >> z) {
            pcl::PointXYZ point;
            point.x = x;
            point.y = y;
            point.z = z;
            points->points.push_back(point);
        } else {
            logAndCapture("Invalid format at line " + std::to_string(line_count) + ": " + line,
                          "WARNING");
        }
    }

    points->width = points->points.size();
    points->height = 1;
    points->is_dense = true;

    file.close();
    logAndCapture("Loaded " + std::to_string(points->size()) + " points from TXT file: " + filename,
                  "INFO");
    return true;
}

bool PalletRecognizer::loadPointCloudFromPLY(const std::string &filename,
                                             pcl::PointCloud<pcl::PointXYZ>::Ptr &points) {
    if (!points) {
        points = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
    }
    points->clear();

    if (pcl::io::loadPLYFile(filename, *points) != 0) {
        logAndCapture("Failed to load PLY file: " + filename, "ERROR");
        return false;
    }

    logAndCapture("Loaded " + std::to_string(points->size()) + " points from PLY file: " + filename,
                  "INFO");
    return true;
}

bool PalletRecognizer::loadPointCloudFromPLYWithTransform(
    const std::string &filename, pcl::PointCloud<pcl::PointXYZ>::Ptr &points) {
    if (!points) {
        points = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
    }
    points->clear();

    // 先读取PLY文件
    if (pcl::io::loadPLYFile(filename, *points) != 0) {
        logAndCapture("Failed to load PLY file: " + filename, "ERROR");
        return false;
    }

    // 应用坐标转换：根据深度相机驱动的坐标系转换
    // 文件点云的z -> 现在点云的x (深度方向)
    // 文件点云的y -> 现在点云的-z (高度方向，向上为正)
    // 文件点云的x -> 现在点云的y (左右方向)

    for (auto &point : points->points) {
        // 保存原始坐标
        float original_x = point.x;
        float original_y = point.y;
        float original_z = point.z;

        // 应用坐标转换
        point.x = original_z;   // 文件z -> 当前x (深度)
        point.y = original_x;   // 文件x -> 当前y (左右)
        point.z = -original_y;  // 文件y -> 当前-z (高度)
    }

    logAndCapture("Loaded and transformed " + std::to_string(points->size()) +
                      " points from PLY file: " + filename,
                  "INFO");
    logAndCapture("Coordinate system conversion applied for PLY file:", "INFO");
    logAndCapture("  File Z (depth) -> Current X (forward)", "INFO");
    logAndCapture("  File X (left-right) -> Current Y (left-right)", "INFO");
    logAndCapture("  File Y (height) -> Current Z (upward, negated)", "INFO");

    return true;
}

// 点云文件保存接口实现
bool PalletRecognizer::savePointCloudToFile(const std::string &filename,
                                            const pcl::PointCloud<pcl::PointXYZ>::Ptr &points) {
    if (!params_->enable_file_io) {
        logAndCapture("File I/O is disabled", "WARNING");
        return false;
    }

    if (!points || points->empty()) {
        logAndCapture("Point cloud is null or empty", "ERROR");
        return false;
    }

    std::string extension = getFileExtension(filename);

    if (extension == "txt") {
        return savePointCloudToTXT(filename, points);
    } else if (extension == "ply") {
        return savePointCloudToPLY(filename, points);
    } else {
        logAndCapture(
            "Unsupported file format: " + extension + ". Only TXT format is currently supported.",
            "ERROR");
        return false;
    }
}

bool PalletRecognizer::savePointCloudToTXT(const std::string &filename,
                                           const pcl::PointCloud<pcl::PointXYZ>::Ptr &points) {
    if (!points || points->empty()) {
        logAndCapture("Point cloud is null or empty", "ERROR");
        return false;
    }

    std::ofstream file(filename);

    if (!file.is_open()) {
        logAndCapture("Failed to create TXT file: " + filename, "ERROR");
        return false;
    }

    for (const auto &point : points->points) {
        file << point.x << " " << point.y << " " << point.z << "\n";
    }

    file.close();
    logAndCapture("Saved " + std::to_string(points->size()) + " points to TXT file: " + filename,
                  "INFO");
    return true;
}

bool PalletRecognizer::savePointCloudToPLY(const std::string &filename,
                                           const pcl::PointCloud<pcl::PointXYZ>::Ptr &points) {
    if (!points || points->empty()) {
        logAndCapture("Point cloud is null or empty", "ERROR");
        return false;
    }

    if (pcl::io::savePLYFile(filename, *points) != 0) {
        logAndCapture("Failed to save PLY file: " + filename, "ERROR");
        return false;
    }

    logAndCapture("Saved " + std::to_string(points->size()) + " points to PLY file: " + filename,
                  "INFO");
    return true;
}

// 辅助函数实现
std::string PalletRecognizer::getFileExtension(const std::string &filename) {
    std::filesystem::path path(filename);
    std::string extension = path.extension().string();

    // 移除点号并转换为小写
    if (!extension.empty() && extension[0] == '.') {
        extension = extension.substr(1);
    }

    // 转换为小写
    std::transform(extension.begin(), extension.end(), extension.begin(), ::tolower);

    return extension;
}

bool PalletRecognizer::fileExists(const std::string &filename) {
    return std::filesystem::exists(filename);
}

pcl::PointCloud<pcl::PointXYZ>::Ptr PalletRecognizer::extractROI(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &input_points) {
    if (!input_points || input_points->empty()) {
        return pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
    }

    // 创建ROI过滤后的点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr roi_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    roi_cloud->points.reserve(input_points->size());

    // 手动过滤点云，应用3D ROI
    for (const auto &point : input_points->points) {
        // 检查点是否在ROI范围内
        if (point.x >= params_->roi_x_min && point.x <= params_->roi_x_max &&
            point.y >= params_->roi_y_min && point.y <= params_->roi_y_max &&
            point.z >= params_->roi_z_min && point.z <= params_->roi_z_max) {
            roi_cloud->points.push_back(point);
        }
    }

    roi_cloud->width = roi_cloud->points.size();
    roi_cloud->height = 1;
    roi_cloud->is_dense = true;

    // 调试模式：保存ROI过滤后的点云
    if (enable_debug_) {
        std::string debug_filename =
            debug_output_dir_ + "/" + generateTimestampedFilename("02_roi_filtered_points.ply");
        savePointCloudToPLY(debug_filename, roi_cloud);
        logAndCapture("Debug: Saved ROI filtered point cloud to " + debug_filename, "INFO");
    }

    logAndCapture("ROI filtering: " + std::to_string(input_points->size()) + " -> " +
                      std::to_string(roi_cloud->size()) + " points",
                  "INFO");

    return roi_cloud;
}

PalletDetectionResult_Ptr PalletRecognizer::detectPalletFromClusters(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &input_points) {
    // 重置当前检测结果
    result->is_detected = false;
    result->three_cluster_success = false;
    result->two_cluster_success = false;

    if (!input_points || input_points->empty()) {
        result->is_detected = false;
        return result;
    }

    // 预处理点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr processed_points =
        preprocessPointCloudWithTiming(input_points, result->timing_stats);

    if (!processed_points || processed_points->empty()) {
        result->is_detected = false;
        return result;
    }

    // 执行聚类
    std::vector<pcl::PointIndices> cluster_indices =
        performClusteringWithTiming(processed_points, result->timing_stats);

    // 调试模式：保存聚类结果
    if (enable_debug_) {
        saveClusterResults(processed_points, cluster_indices);
    }

    // 分析聚类寻找栈板
    bool pallet_found = analyzeClustersForPallet(processed_points, cluster_indices, result);

    if (!pallet_found) {
        logAndCapture("No pallet candidates found after analyzing " +
                          std::to_string(cluster_indices.size()) + " clusters",
                      "INFO");
    }

    return result;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr PalletRecognizer::preprocessPointCloudWithTiming(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &input_points,
    std::map<std::string, float> &timing_stats) {
    step_start_times_["preprocess"] = std::chrono::high_resolution_clock::now();
    pcl::PointCloud<pcl::PointXYZ>::Ptr processed_points = preprocessPointCloud(input_points);
    auto preprocess_end = std::chrono::high_resolution_clock::now();
    auto preprocess_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        preprocess_end - step_start_times_["preprocess"]);

    timing_stats["preprocess"] = preprocess_duration.count() / 1000.0;
    logAndCapture("Point cloud preprocessing completed (耗时: " +
                      std::to_string(timing_stats["preprocess"]) + " ms)",
                  "INFO");

    return processed_points;
}

std::vector<pcl::PointIndices> PalletRecognizer::performClusteringWithTiming(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &processed_points,
    std::map<std::string, float> &timing_stats) {
    // 创建KD树用于聚类
    step_start_times_["kdtree"] = std::chrono::high_resolution_clock::now();
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(processed_points);
    auto kdtree_end = std::chrono::high_resolution_clock::now();
    auto kdtree_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        kdtree_end - step_start_times_["kdtree"]);

    timing_stats["kdtree"] = kdtree_duration.count() / 1000.0;
    logAndCapture(
        "KD-tree construction completed (耗时: " + std::to_string(timing_stats["kdtree"]) + " ms)",
        "INFO");

    // 设置聚类参数
    cluster_extractor_.setInputCloud(processed_points);
    cluster_extractor_.setSearchMethod(tree);

    // 执行聚类
    step_start_times_["clustering"] = std::chrono::high_resolution_clock::now();
    std::vector<pcl::PointIndices> cluster_indices;
    cluster_extractor_.extract(cluster_indices);
    auto clustering_end = std::chrono::high_resolution_clock::now();
    auto clustering_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        clustering_end - step_start_times_["clustering"]);

    timing_stats["clustering"] = clustering_duration.count() / 1000.0;
    logAndCapture("Clustering completed, found " + std::to_string(cluster_indices.size()) +
                      " clusters (耗时: " + std::to_string(timing_stats["clustering"]) + " ms)",
                  "INFO");

    // 记录聚类统计信息
    int total_cluster_points = 0;
    for (const auto &cluster : cluster_indices) {
        total_cluster_points += cluster.indices.size();
    }
    logAndCapture("Total points in all clusters: " + std::to_string(total_cluster_points) +
                      " (original: " + std::to_string(processed_points->size()) + ")",
                  "INFO");

    return cluster_indices;
}

void PalletRecognizer::saveClusterResults(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &processed_points,
    const std::vector<pcl::PointIndices> &cluster_indices) {
    for (size_t i = 0; i < cluster_indices.size(); ++i) {
        const auto &cluster = cluster_indices[i];
        if (cluster.indices.size() >= params_->min_cluster_size) {
            pcl::PointCloud<pcl::PointXYZ>::Ptr cluster_points(new pcl::PointCloud<pcl::PointXYZ>);
            cluster_points->points.reserve(cluster.indices.size());

            for (int index : cluster.indices) {
                cluster_points->points.push_back(processed_points->points[index]);
            }
            cluster_points->width = cluster_points->points.size();
            cluster_points->height = 1;
            cluster_points->is_dense = true;

            std::string debug_filename =
                debug_output_dir_ + "/" +
                generateTimestampedFilename("05_cluster_" + std::to_string(i) + ".ply");
            savePointCloudToPLY(debug_filename, cluster_points);
            logAndCapture("Debug: Saved cluster " + std::to_string(i) + " to " + debug_filename,
                          "INFO");
        }
    }
}

bool PalletRecognizer::analyzeClustersForPallet(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &processed_points,
    const std::vector<pcl::PointIndices> &cluster_indices, PalletDetectionResult_Ptr &result) {
    for (size_t cluster_idx = 0; cluster_idx < cluster_indices.size(); ++cluster_idx) {
        const auto &cluster = cluster_indices[cluster_idx];

        if (cluster.indices.size() < params_->min_cluster_size) {
            logAndCapture("Skipping cluster " + std::to_string(cluster_idx) +
                              " (size: " + std::to_string(cluster.indices.size()) +
                              " < min: " + std::to_string(params_->min_cluster_size) + ")",
                          "INFO");
            continue;
        }

        logAndCapture("Analyzing cluster " + std::to_string(cluster_idx) + " with " +
                          std::to_string(cluster.indices.size()) + " points",
                      "INFO");

        // 提取聚类点云
        pcl::PointCloud<pcl::PointXYZ>::Ptr cluster_points =
            extractClusterPoints(processed_points, cluster);

        // 判断是否为栈板候选
        if (isPalletCandidateWithTiming(cluster_points, result->timing_stats)) {
            // 判断是否需要执行点云填充，如果需要则执行
            if (params_->enable_point_cloud_fill) {
                logAndCapture("Executing pallet point cloud filling...", "INFO");
                // step1 执行点云填充
                executePalletPointCloudFilling(result);
            } else {
                logAndCapture("Skipping pallet point cloud filling:", "INFO");
                if (!params_->enable_point_cloud_fill) {
                    logAndCapture("  - Point cloud filling is disabled", "INFO");
                }
                if (left_boundary_points_->empty()) {
                    logAndCapture("  - Left boundary points are empty", "INFO");
                }
                if (right_boundary_points_->empty()) {
                    logAndCapture("  - Right boundary points are empty", "INFO");
                }
            }

            return true;  // 找到栈板，返回
        } else {
            logAndCapture(
                "Cluster " + std::to_string(cluster_idx) + " rejected as pallet candidate", "INFO");
        }
    }

    return false;  // 没有找到栈板
}

pcl::PointCloud<pcl::PointXYZ>::Ptr PalletRecognizer::extractClusterPoints(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &processed_points, const pcl::PointIndices &cluster) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cluster_points(new pcl::PointCloud<pcl::PointXYZ>);
    cluster_points->points.reserve(cluster.indices.size());

    for (int index : cluster.indices) {
        cluster_points->points.push_back(processed_points->points[index]);
    }
    cluster_points->width = cluster_points->points.size();
    cluster_points->height = 1;
    cluster_points->is_dense = true;

    return cluster_points;
}

bool PalletRecognizer::isPalletCandidateWithTiming(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &cluster_points,
    std::map<std::string, float> &timing_stats) {
    step_start_times_["pallet_candidate"] = std::chrono::high_resolution_clock::now();
    bool is_candidate = isPalletCandidate(cluster_points);
    auto pallet_candidate_end = std::chrono::high_resolution_clock::now();
    auto pallet_candidate_duration = std::chrono::duration_cast<std::chrono::microseconds>(
        pallet_candidate_end - step_start_times_["pallet_candidate"]);

    timing_stats["pallet_candidate"] = pallet_candidate_duration.count() / 1000.0;
    logAndCapture("Pallet candidate validation completed (耗时: " +
                      std::to_string(timing_stats["pallet_candidate"]) + " ms)",
                  "INFO");

    return is_candidate;
}

void PalletRecognizer::executePalletPointCloudFilling(PalletDetectionResult_Ptr &result) {
    // 检查是否有边界点云数据
    if (!left_boundary_points_->empty() && !right_boundary_points_->empty()) {
        logAndCapture("Using boundary point clouds for filling:", "INFO");
        logAndCapture(
            "  Left boundary: " + std::to_string(left_boundary_points_->size()) + " points",
            "INFO");
        logAndCapture(
            "  Right boundary: " + std::to_string(right_boundary_points_->size()) + " points",
            "INFO");

        // 调用点云填充函数，获取端点信息
        step_start_times_["point_cloud_fill"] = std::chrono::high_resolution_clock::now();

        // 声明端点变量
        Eigen::Vector3f leftmost_point, rightmost_point, left_extended_point, right_extended_point;

        fillPalletPointCloud(left_boundary_points_, right_boundary_points_, result->orientation,
                             filled_pallet_points_, leftmost_point, rightmost_point,
                             left_extended_point, right_extended_point);

        auto point_cloud_fill_end = std::chrono::high_resolution_clock::now();
        auto point_cloud_fill_duration = std::chrono::duration_cast<std::chrono::microseconds>(
            point_cloud_fill_end - step_start_times_["point_cloud_fill"]);

        result->timing_stats["point_cloud_fill"] = point_cloud_fill_duration.count() / 1000.0;
        logAndCapture("Point cloud filling completed (耗时: " +
                          std::to_string(result->timing_stats["point_cloud_fill"]) + " ms)",
                      "INFO");

        if (!filled_pallet_points_->empty()) {
            logAndCapture("Pallet point cloud filling completed: " +
                              std::to_string(filled_pallet_points_->size()) + " points",
                          "INFO");
            // 将填充后的点云保存到结果中
            result->filled_pallet_points = filled_pallet_points_;

            // 保存端点信息到结果中（使用新的封装结构体）
            result->endpoints = PalletEndpoints(leftmost_point, rightmost_point,
                                                left_extended_point, right_extended_point);

            logAndCapture("Pallet endpoints saved to result:", "INFO");
            logAndCapture(result->endpoints.toString(), "INFO");
        } else {
            logAndCapture("Pallet point cloud filling failed", "WARNING");
        }
    } else {
        logAndCapture("No boundary point clouds available, skipping filling", "INFO");
    }
}

void PalletRecognizer::computeBoundingBox(const pcl::PointCloud<pcl::PointXYZ>::Ptr &points,
                                          Eigen::Vector3f &min_point, Eigen::Vector3f &max_point) {
    if (!points || points->empty()) {
        min_point = Eigen::Vector3f::Zero();
        max_point = Eigen::Vector3f::Zero();
        return;
    }

    min_point = Eigen::Vector3f(points->points[0].x, points->points[0].y, points->points[0].z);
    max_point = min_point;

    for (const auto &point : points->points) {
        min_point = min_point.cwiseMin(Eigen::Vector3f(point.x, point.y, point.z));
        max_point = max_point.cwiseMax(Eigen::Vector3f(point.x, point.y, point.z));
    }
}

bool PalletRecognizer::isPalletCandidate(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &cluster_points) {
    logAndCapture("===============isPalletCandidate===================", "INFO");
    if (!cluster_points || cluster_points->size() < params_->min_cluster_size) {
        logAndCapture("Pallet candidate check failed: cluster size " +
                          std::to_string(cluster_points ? cluster_points->size() : 0) +
                          " < min required " + std::to_string(params_->min_cluster_size),
                      "INFO");
        return false;
    }

    // 计算边界框
    Eigen::Vector3f min_point, max_point;
    computeBoundingBox(cluster_points, min_point, max_point);

    Eigen::Vector3f dimensions = max_point - min_point;

    // 增加角度筛选：计算栈板朝向角度，判断是否合理
    bool angle_ok = false;
    logAndCapture("  Angle validation: calculating pallet orientation for additional filtering",
                  "INFO");

    try {
        // 使用RANSAC平面拟合提取栈板顶面
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);

        // 创建SAC分割对象
        pcl::SACSegmentation<pcl::PointXYZ> seg;
        seg.setOptimizeCoefficients(true);
        seg.setModelType(pcl::SACMODEL_PLANE);
        seg.setMethodType(pcl::SAC_RANSAC);
        seg.setDistanceThreshold(0.02f);  // 2cm平面拟合容差
        seg.setInputCloud(cluster_points);
        seg.segment(*inliers, *coefficients);

        if (inliers->indices.empty()) {
            logAndCapture("    Failed to extract pallet plane, angle validation skipped",
                          "WARNING");
            angle_ok = true;  // 如果平面拟合失败，跳过角度验证
        } else {
            // 使用封装的函数计算yaw角
            float yaw = calculateYawFromPlaneCoefficients(coefficients);

            result->orientation = Eigen::Vector3f(0.0f, 0.0f, yaw);
            // 角度筛选条件：yaw角应该在合理范围内（栈板不应该倾斜过大）
            float max_yaw_angle = M_PI / 3.0f;  // 30度
            angle_ok = std::abs(yaw) <= max_yaw_angle;

            logAndCapture("    Angle validation result: " + std::string(angle_ok ? "✓" : "✗"),
                          "INFO");
            logAndCapture("      Yaw angle: " + std::to_string(yaw) + " rad (" +
                              std::to_string(yaw * 180.0f / M_PI) + " deg)",
                          "INFO");
            logAndCapture("      Max allowed yaw: ±" + std::to_string(max_yaw_angle) + " rad (±" +
                              std::to_string(max_yaw_angle * 180.0f / M_PI) + " deg)",
                          "INFO");
            logAndCapture("      Angle within range: " + std::string(angle_ok ? "✓" : "✗"), "INFO");

            // 调试模式：保存平面拟合结果
            if (enable_debug_) {
                // 保存平面内点云
                pcl::PointCloud<pcl::PointXYZ>::Ptr plane_points(
                    new pcl::PointCloud<pcl::PointXYZ>);
                for (int index : inliers->indices) {
                    plane_points->points.push_back(cluster_points->points[index]);
                }
                plane_points->width = plane_points->points.size();
                plane_points->height = 1;
                plane_points->is_dense = true;

                std::string debug_filename =
                    debug_output_dir_ + "/" +
                    generateTimestampedFilename("09_pallet_plane_points.ply");
                savePointCloudToPLY(debug_filename, plane_points);
                std::string plane_msg = "Debug: Saved pallet plane points to " + debug_filename +
                                        " (" + std::to_string(plane_points->size()) + " points)";
                logAndCapture(plane_msg, "INFO");
            }

            // 计算平面在Y方向最左边和最右边的边界点云（这是算法逻辑的一部分，不是调试功能）
            if (inliers->indices.size() > 0) {
                // 创建平面点云用于边界计算
                pcl::PointCloud<pcl::PointXYZ>::Ptr plane_points(
                    new pcl::PointCloud<pcl::PointXYZ>);
                for (int index : inliers->indices) {
                    plane_points->points.push_back(cluster_points->points[index]);
                }
                plane_points->width = plane_points->points.size();
                plane_points->height = 1;
                plane_points->is_dense = true;

                // 按Y坐标排序
                std::vector<std::pair<int, float>> y_sorted_indices;
                for (size_t i = 0; i < plane_points->size(); ++i) {
                    y_sorted_indices.push_back({static_cast<int>(i), plane_points->points[i].y});
                }

                // 按Y坐标排序（从小到大）
                std::sort(y_sorted_indices.begin(), y_sorted_indices.end(),
                          [](const std::pair<int, float> &a, const std::pair<int, float> &b) {
                              return a.second < b.second;
                          });

                logAndCapture("      Plane Y-direction boundary points:", "INFO");

                // 输出最左边的10个点（Y坐标最小）
                logAndCapture("        Leftmost 10 points (Y min):", "INFO");
                int left_count = std::min(10, static_cast<int>(y_sorted_indices.size()));
                // 输出最右边的10个点（Y坐标最大）
                logAndCapture("        Rightmost 10 points (Y max):", "INFO");
                int right_count = std::min(10, static_cast<int>(y_sorted_indices.size()));
                // 保存最左边和最右边的点云
                pcl::PointCloud<pcl::PointXYZ>::Ptr left_boundary_points(
                    new pcl::PointCloud<pcl::PointXYZ>);
                pcl::PointCloud<pcl::PointXYZ>::Ptr right_boundary_points(
                    new pcl::PointCloud<pcl::PointXYZ>);

                // 最左边的点
                for (int i = 0; i < left_count; ++i) {
                    int idx = y_sorted_indices[i].first;
                    left_boundary_points->points.push_back(plane_points->points[idx]);
                }
                left_boundary_points->width = left_boundary_points->points.size();
                left_boundary_points->height = 1;
                left_boundary_points->is_dense = true;

                // 最右边的点
                for (int i = 0; i < right_count; ++i) {
                    int idx = y_sorted_indices[y_sorted_indices.size() - 1 - i].first;
                    right_boundary_points->points.push_back(plane_points->points[idx]);
                }
                right_boundary_points->width = right_boundary_points->points.size();
                right_boundary_points->height = 1;
                right_boundary_points->is_dense = true;

                // 保存到成员变量中（这是算法逻辑的一部分，不是调试功能）
                *left_boundary_points_ = *right_boundary_points;
                *right_boundary_points_ = *left_boundary_points;

                // 调试模式：保存边界点云文件
                if (enable_debug_) {
                    // 保存边界点云
                    std::string left_filename =
                        debug_output_dir_ + "/" +
                        generateTimestampedFilename("11_left_boundary_points.ply");
                    std::string right_filename =
                        debug_output_dir_ + "/" +
                        generateTimestampedFilename("12_right_boundary_points.ply");
                    savePointCloudToPLY(left_filename, left_boundary_points);
                    savePointCloudToPLY(right_filename, right_boundary_points);
                    logAndCapture("Debug: Saved left boundary points to " + left_filename + " (" +
                                      std::to_string(left_boundary_points->size()) + " points)",
                                  "INFO");
                    logAndCapture("Debug: Saved right boundary points to " + right_filename + " (" +
                                      std::to_string(right_boundary_points->size()) + " points)",
                                  "INFO");
                }
            }
        }

    } catch (const std::exception &e) {
        logAndCapture("    Error during angle validation: ", "ERROR");
        angle_ok = true;  // 如果出错，跳过角度验证
    }

    // 如果角度验证失败，直接返回false
    if (!angle_ok) {
        logAndCapture("  Angle validation failed, pallet rejected", "INFO");
        result->is_detected = false;
        return false;
    }

    // 首先判断：栈板墩面检测
    // 通过直通滤波按高度过滤得到墩面点云，再聚类得到三个聚类
    logAndCapture("  Pallet support surface detection:", "INFO");

    // 1. 直通滤波：提取墩面高度附近的点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr support_surface_points(new pcl::PointCloud<pcl::PointXYZ>);
    float ground_height = min_point[2];                             // 地面高度
    float support_height_min = params_->pallet_support_height_min;  // 墩面最低高度
    float support_height_max = params_->pallet_support_height_max;  // 墩面最高高度

    for (const auto &point : cluster_points->points) {
        if (point.z >= support_height_min && point.z <= support_height_max) {
            support_surface_points->points.push_back(point);
        }
    }
    support_surface_points->width = support_surface_points->points.size();
    support_surface_points->height = 1;
    support_surface_points->is_dense = true;

    logAndCapture("    Ground height: " + std::to_string(ground_height) + " m", "INFO");
    logAndCapture("    Support height range: [" + std::to_string(support_height_min) + ", " +
                      std::to_string(support_height_max) + "] m",
                  "INFO");
    logAndCapture("    Support surface points: " + std::to_string(support_surface_points->size()) +
                      "/" + std::to_string(cluster_points->size()),
                  "INFO");

    // 调试模式：保存墩面高度范围内的所有点云
    if (enable_debug_) {
        std::string debug_filename =
            debug_output_dir_ + "/" +
            generateTimestampedFilename("08_support_height_filtered_points.ply");
        savePointCloudToPLY(debug_filename, support_surface_points);
        std::string support_msg = "Debug: Saved support height filtered points to " +
                                  debug_filename + " (" +
                                  std::to_string(support_surface_points->size()) + " points)";
        logAndCapture(support_msg, "INFO");
    }

    // 2. 对墩面点云进行聚类，期望得到三个聚类（三个墩面）
    if (support_surface_points->size() < 10) {  // 墩面点云太少，无法有效聚类
        logAndCapture("    Support surface clustering failed: too few points < 20", "INFO");
        logAndCapture("    Support surface validation: ✗", "INFO");
        result->is_detected = false;
        return false;  // 直接返回失败
    } else {
        // 创建KD树用于聚类
        pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
        tree->setInputCloud(support_surface_points);

        // 设置聚类参数（针对墩面点云调整）
        pcl::EuclideanClusterExtraction<pcl::PointXYZ> support_cluster_extractor;
        support_cluster_extractor.setClusterTolerance(0.05f);  // 5cm聚类容差
        support_cluster_extractor.setMinClusterSize(8);        // 最小10个点
        support_cluster_extractor.setMaxClusterSize(200);      // 最大1000个点
        support_cluster_extractor.setInputCloud(support_surface_points);
        support_cluster_extractor.setSearchMethod(tree);

        // 执行聚类
        std::vector<pcl::PointIndices> support_cluster_indices;
        support_cluster_extractor.extract(support_cluster_indices);

        logAndCapture(
            "    Support surface clusters found: " + std::to_string(support_cluster_indices.size()),
            "INFO");

        // 3. 按Y轴顺序排列聚类，计算相邻聚类之间的距离
        if (support_cluster_indices.size() == 3) {  // 必须恰好检测到3个墩面
            // 使用封装的函数验证三墩面支撑面
            bool support_surface_ok =
                validateThreeClusterSupportSurface(support_cluster_indices, support_surface_points,
                                                   cluster_points, dimensions, angle_ok);
            result->three_cluster_success = support_surface_ok;  // 三墩面判断成功标志

            if (support_surface_ok) {
                logAndCapture(
                    "    Three-cluster pallet validation: ✓ ACCEPTED (all conditions met)", "INFO");
                result->is_detected = true;
                return true;  // 直接返回成功
            } else {
                logAndCapture(
                    "    Three-cluster pallet validation: ✗ REJECTED (size or angle conditions not "
                    "met)",
                    "INFO");
                result->is_detected = false;
                return false;  // 直接返回失败
            }
        } else if (support_cluster_indices.size() == 2) {  // 处理两个墩面的情况
            // 使用封装的函数验证两墩面支撑面
            bool support_surface_ok =
                validateTwoClusterSupportSurface(support_cluster_indices, support_surface_points,
                                                 cluster_points, dimensions, angle_ok);
            result->two_cluster_success = support_surface_ok;  // 两墩面判断成功标志

            if (support_surface_ok) {
                logAndCapture(
                    "    Two-cluster pallet validation: ✓ ACCEPTED (relaxed conditions met)",
                    "INFO");
                result->is_detected = true;
                return true;  // 直接返回成功
            } else {
                logAndCapture(
                    "    Two-cluster pallet validation: ✗ REJECTED (relaxed conditions not met)",
                    "INFO");
                result->is_detected = false;
                return false;  // 直接返回失败
            }
        } else {
            logAndCapture("    Support surface validation: != 3 or 2 required", "INFO");
            result->three_cluster_success = false;
            result->two_cluster_success = false;
            result->is_detected = false;
            return false;  // 直接返回失败
        }
    }

    // 如果执行到这里，说明没有满足任何条件
    logAndCapture("  Pallet validation: ✗ REJECTED (no conditions met)", "INFO");
    result->is_detected = false;
    return false;
}

void PalletRecognizer::fillPalletPointCloud(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &left_boundary_points,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &right_boundary_points,
    const Eigen::Vector3f &orientation, pcl::PointCloud<pcl::PointXYZ>::Ptr &filled_points,
    Eigen::Vector3f &leftmost_point, Eigen::Vector3f &rightmost_point,
    Eigen::Vector3f &left_extended_point, Eigen::Vector3f &right_extended_point) {
    if (!left_boundary_points || !right_boundary_points || left_boundary_points->empty() ||
        right_boundary_points->empty()) {
        logAndCapture("Boundary point clouds are empty, cannot fill pallet", "WARNING");
        return;
    }

    if (!params_->enable_point_cloud_fill) {
        logAndCapture("Point cloud filling is disabled", "INFO");
        return;
    }

    try {
        // 清空输出点云
        filled_points->clear();

        // 获取栈板朝向的yaw角
        float yaw = orientation[2];

        // 填充方向应该沿yaw方向
        // yaw角是法向量在XY平面上的投影与X轴的夹角
        // 填充方向 = [cos(yaw), sin(yaw), 0]（沿yaw方向）
        float direction_x = std::cos(yaw);
        float direction_y = std::sin(yaw);

        // 计算后表面填充方向（与前面填充方向相反，形成完整的矩形）
        float back_direction_x = direction_x;  // 相反方向
        float back_direction_y = direction_y;  // 相反方向

        logAndCapture("===============Pallet point cloud filling===================", "INFO");
        logAndCapture("  Yaw angle: " + std::to_string(yaw) + " rad (" +
                          std::to_string(yaw * 180.0f / M_PI) + " deg)",
                      "INFO");
        logAndCapture("  Pallet length: " + std::to_string(params_->pallet_length_for_fill) + " m",
                      "INFO");
        logAndCapture("  Fill density: " + std::to_string(params_->fill_point_density) + " m",
                      "INFO");

        // 计算填充步数
        int fill_steps =
            static_cast<int>(params_->pallet_length_for_fill / params_->fill_point_density) + 1;
        // 为每个边界点生成填充点云
        int total_filled_points = 0;
        // 找到左边界最左的点（Y坐标最小）
        pcl::PointXYZ leftmost_point_pcl = left_boundary_points->points[0];
        float leftmost_y = leftmost_point_pcl.y;
        for (const auto &left_point : left_boundary_points->points) {
            if (left_point.y < leftmost_y) {
                leftmost_y = left_point.y;
                leftmost_point_pcl = left_point;
            }
        }

        // 找到右边界最右的点（Y坐标最大）
        pcl::PointXYZ rightmost_point_pcl = right_boundary_points->points[0];
        float rightmost_y = rightmost_point_pcl.y;
        for (const auto &right_point : right_boundary_points->points) {
            if (right_point.y > rightmost_y) {
                rightmost_y = right_point.y;
                rightmost_point_pcl = right_point;
            }
        }

        // 保存最左和最右点到输出参数
        leftmost_point =
            Eigen::Vector3f(leftmost_point_pcl.x, leftmost_point_pcl.y, leftmost_point_pcl.z);
        rightmost_point =
            Eigen::Vector3f(rightmost_point_pcl.x, rightmost_point_pcl.y, rightmost_point_pcl.z);

        logAndCapture("  Leftmost point: [" + std::to_string(leftmost_point_pcl.x) + ", " +
                          std::to_string(leftmost_point_pcl.y) + ", " +
                          std::to_string(leftmost_point_pcl.z) + "]",
                      "INFO");
        logAndCapture("  Rightmost point: [" + std::to_string(rightmost_point_pcl.x) + ", " +
                          std::to_string(rightmost_point_pcl.y) + ", " +
                          std::to_string(rightmost_point_pcl.z) + "]",
                      "INFO");

        // 计算延伸后的外侧端点
        pcl::PointXYZ left_end_point, right_end_point;
        float max_distance = (fill_steps - 1) * params_->fill_point_density;  // 最大延伸距离

        // 左边界延伸后的外侧端点
        left_end_point.x = leftmost_point_pcl.x + direction_x * max_distance;
        left_end_point.y = leftmost_point_pcl.y + direction_y * max_distance;
        left_end_point.z = params_->fill_height;

        // 右边界延伸后的外侧端点
        right_end_point.x = rightmost_point_pcl.x + direction_x * max_distance;
        right_end_point.y = rightmost_point_pcl.y + direction_y * max_distance;
        right_end_point.z = params_->fill_height;

        // 保存延伸后的端点到输出参数
        left_extended_point = Eigen::Vector3f(left_end_point.x, left_end_point.y, left_end_point.z);
        right_extended_point =
            Eigen::Vector3f(right_end_point.x, right_end_point.y, right_end_point.z);

        logAndCapture("  Extended left endpoint: [" + std::to_string(left_end_point.x) + ", " +
                          std::to_string(left_end_point.y) + ", " +
                          std::to_string(left_end_point.z) + "]",
                      "INFO");
        logAndCapture("  Extended right endpoint: [" + std::to_string(right_end_point.x) + ", " +
                          std::to_string(right_end_point.y) + ", " +
                          std::to_string(right_end_point.z) + "]",
                      "INFO");

        // 只处理最左点 - 沿填充方向延伸（前表面）
        for (int step = 0; step < fill_steps; ++step) {
            float distance = step * params_->fill_point_density;

            // 沿填充方向延伸点云（前表面）
            pcl::PointXYZ filled_point;
            filled_point.x = leftmost_point_pcl.x + direction_x * distance;
            filled_point.y = leftmost_point_pcl.y + direction_y * distance;
            filled_point.z = params_->fill_height;  // 使用参数化的填充高度

            filled_points->points.push_back(filled_point);
            total_filled_points++;
        }

        // 只处理最右点 - 沿填充方向延伸（前表面）
        for (int step = 0; step < fill_steps; ++step) {
            float distance = step * params_->fill_point_density;

            // 沿填充方向延伸点云（前表面）
            pcl::PointXYZ filled_point;
            filled_point.x = rightmost_point_pcl.x + direction_x * distance;
            filled_point.y = rightmost_point_pcl.y + direction_y * distance;
            filled_point.z = params_->fill_height;  // 使用参数化的填充高度

            filled_points->points.push_back(filled_point);
            total_filled_points++;
        }

        // 添加栈板后面的点云
        // 使用延伸后的外侧端点
        bool found_left_end = true, found_right_end = true;

        // 计算Y坐标范围用于调试信息
        float overall_y_min = leftmost_y;
        float overall_y_max = rightmost_y;
        int y_fill_steps =
            static_cast<int>((overall_y_max - overall_y_min) / params_->fill_point_density) + 1;

        // 声明后面点云相关的变量
        int back_sampling_steps = 0;

        if (found_left_end && found_right_end) {
            // 计算左右末端点之间的距离
            float end_distance = std::sqrt(std::pow(right_end_point.x - left_end_point.x, 2) +
                                           std::pow(right_end_point.y - left_end_point.y, 2));

            // 计算采样步数
            back_sampling_steps = static_cast<int>(end_distance / params_->fill_point_density) + 1;
            // 在左右末端点之间按间隔采样生成后面点云
            for (int step = 0; step <= back_sampling_steps; ++step) {
                float t = static_cast<float>(step) / back_sampling_steps;  // 插值参数 [0, 1]

                // 线性插值生成后面点云（使用统一高度）
                pcl::PointXYZ back_point;
                back_point.x = left_end_point.x + t * (right_end_point.x - left_end_point.x);
                back_point.y = left_end_point.y + t * (right_end_point.y - left_end_point.y);
                back_point.z = params_->fill_height;  // 使用参数化的填充高度

                // 也添加原始的插值点
                filled_points->points.push_back(back_point);
                total_filled_points++;
            }

            logAndCapture(
                "  Back surface points generated: " + std::to_string((back_sampling_steps + 1)),
                "INFO");
        } else {
            logAndCapture("  Could not find end points for back surface generation", "WARNING");
        }

        // 设置点云属性
        filled_points->width = filled_points->points.size();
        filled_points->height = 1;
        filled_points->is_dense = true;

        logAndCapture("  Total filled points generated: " + std::to_string(total_filled_points),
                      "INFO");
        logAndCapture("  Left boundary points: " + std::to_string(left_boundary_points->size()),
                      "INFO");
        logAndCapture("  Right boundary points: " + std::to_string(right_boundary_points->size()),
                      "INFO");

        // 调试模式：保存填充后的点云
        if (enable_debug_) {
            std::string debug_filename = debug_output_dir_ + "/" +
                                         generateTimestampedFilename("13_filled_pallet_points.ply");
            savePointCloudToPLY(debug_filename, filled_points);
            std::string filled_msg = "Debug: Saved filled pallet points to " + debug_filename +
                                     " (" + std::to_string(filled_points->size()) + " points)";
            logAndCapture(filled_msg, "INFO");
        }

    } catch (const std::exception &e) {
        logAndCapture("Error during pallet point cloud filling: " + std::string(e.what()), "ERROR");
        filled_points->clear();
    }
}

pcl::PointCloud<pcl::PointXYZ>::Ptr PalletRecognizer::preprocessPointCloud(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &input_points) {
    if (!input_points || input_points->empty()) {
        return pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
    }

    // 体素滤波
    pcl::PointCloud<pcl::PointXYZ>::Ptr voxel_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    voxel_filter_.setInputCloud(input_points);
    voxel_filter_.filter(*voxel_cloud);

    // 调试模式：保存体素滤波后的点云
    if (enable_debug_) {
        std::string debug_filename =
            debug_output_dir_ + "/" + generateTimestampedFilename("03_voxel_filtered_points.ply");
        savePointCloudToPLY(debug_filename, voxel_cloud);
        logAndCapture("Debug: Saved voxel filtered point cloud to " + debug_filename, "INFO");
    }

    // 统计离群点滤波
    // pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    // outlier_filter_.setInputCloud(voxel_cloud);
    // outlier_filter_.filter(*filtered_cloud);

    // 调试模式：保存离群点滤波后的点云
    // if (enable_debug_) {
    //     std::string debug_filename = debug_output_dir_ + "/04_outlier_filtered_points.ply";
    //     savePointCloudToPLY(debug_filename, filtered_cloud);
    //     logAndCapture("Debug: Saved outlier filtered point cloud to " +
    //     std::to_string(debug_filename), "INFO");
    // }

    return voxel_cloud;
}

// 计算平面法向量的yaw角（水平旋转角）
float PalletRecognizer::calculateYawFromPlaneCoefficients(
    const pcl::ModelCoefficients::Ptr &coefficients) {
    if (!coefficients || coefficients->values.size() < 4) {
        logAndCapture("Invalid plane coefficients for yaw calculation", "WARNING");
        return 0.0f;
    }

    // 提取平面法向量 (ax + by + cz + d = 0)
    float a = coefficients->values[0];
    float b = coefficients->values[1];
    float c = coefficients->values[2];
    float d = coefficients->values[3];

    // 平面法向量
    Eigen::Vector3f normal(a, b, c);
    normal.normalize();

    logAndCapture("    Pallet plane extracted:", "INFO");
    // 计算yaw角（水平旋转角）
    // 由于栈板放置在地面，我们关注的是水平面上的旋转
    // yaw角是法向量在XY平面上的投影与X轴的夹角
    // 约束yaw角在[-90°, 90°]范围内

    float yaw = 0.0f;

    // 计算法向量在XY平面上的投影
    Eigen::Vector3f normal_xy = normal;
    normal_xy[2] = 0.0f;  // 忽略Z分量

    if (normal_xy.norm() > 0.001f) {  // 避免除零
        normal_xy.normalize();

        // 计算与X轴的夹角
        float cos_yaw = normal_xy.dot(Eigen::Vector3f::UnitX());
        float sin_yaw = normal_xy.dot(Eigen::Vector3f::UnitY());

        // 使用atan2计算yaw角，范围[-π, π]
        yaw = std::atan2(sin_yaw, cos_yaw);

        // 将yaw角约束在[-90°, 90°]范围内
        if (yaw > M_PI / 2.0f) {
            yaw -= M_PI;  // 如果yaw > 90°，减去180°
        } else if (yaw < -M_PI / 2.0f) {
            yaw += M_PI;  // 如果yaw < -90°，加上180°
        }

        logAndCapture("      Constrained yaw angle: " + std::to_string(yaw) + " rad (" +
                          std::to_string(yaw * 180.0f / M_PI) + " deg)",
                      "INFO");
    } else {
        logAndCapture("      Normal vector is nearly vertical, yaw angle set to 0", "INFO");
        yaw = 0.0f;
    }

    return yaw;
}

// 三墩面支撑面验证
bool PalletRecognizer::validateThreeClusterSupportSurface(
    const std::vector<pcl::PointIndices> &support_cluster_indices,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &support_surface_points,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &cluster_points, const Eigen::Vector3f &dimensions,
    bool angle_ok) {
    logAndCapture("===============validateThreeClusterSupportSurface===================", "INFO");
    // 计算每个聚类的3D中心位置
    std::vector<std::pair<int, Eigen::Vector3f>> cluster_centers;  // <cluster_index, 3d_center>
    for (size_t i = 0; i < support_cluster_indices.size(); ++i) {
        const auto &cluster = support_cluster_indices[i];
        Eigen::Vector3f center_sum = Eigen::Vector3f::Zero();
        for (int index : cluster.indices) {
            const auto &point = support_surface_points->points[index];
            center_sum += Eigen::Vector3f(point.x, point.y, point.z);
        }
        Eigen::Vector3f center = center_sum / cluster.indices.size();
        cluster_centers.push_back({static_cast<int>(i), center});
    }

    // 按Y轴位置排序
    std::sort(cluster_centers.begin(), cluster_centers.end(),
              [](const std::pair<int, Eigen::Vector3f> &a,
                 const std::pair<int, Eigen::Vector3f> &b) { return a.second.y() < b.second.y(); });

    // 计算相邻聚类之间的3D距离
    std::vector<float> distances;
    for (size_t i = 1; i < support_cluster_indices.size(); ++i) {
        float distance = (cluster_centers[i].second - cluster_centers[i - 1].second).norm();
        distances.push_back(distance);
    }

    logAndCapture("    Cluster Y centers (sorted):", "INFO");
    for (const auto &center : cluster_centers) {
        logAndCapture("      Cluster " + std::to_string(center.first) +
                          ": Y = " + std::to_string(center.second.y()) + " m",
                      "INFO");
    }

    logAndCapture("    Adjacent cluster distances:", "INFO");
    for (size_t i = 0; i < distances.size(); ++i) {
        logAndCapture(
            "      Distance " + std::to_string(i) + ": " + std::to_string(distances[i]) + " m",
            "INFO");
    }

    // 4. 判断距离是否大致相等（允许20%的误差）
    bool distances_equal = false;
    if (distances.size() == 2) {  // 3个墩面产生2个相邻距离
        float avg_distance = 0.0f;
        for (float dist : distances) {
            avg_distance += dist;
        }
        avg_distance /= distances.size();

        float tolerance = avg_distance * 0.2f;  // 20%误差
        distances_equal = true;

        for (float dist : distances) {
            if (std::abs(dist - avg_distance) > tolerance) {
                distances_equal = false;
                break;
            }
        }

        logAndCapture("    Average distance: " + std::to_string(avg_distance) + " m", "INFO");
        logAndCapture("    Distance tolerance: ±" + std::to_string(tolerance) + " m", "INFO");
        logAndCapture(
            "    Distances approximately equal: " + std::string(distances_equal ? "✓" : "✗"),
            "INFO");
    }

    // 墩面检测条件：必须恰好检测到3个墩面且距离大致相等
    bool support_surface_ok = (support_cluster_indices.size() == 3) && distances_equal;
    logAndCapture("    Support surface validation: " + std::string(support_surface_ok ? "✓" : "✗") +
                      " (exactly 3 clusters && distances equal)",
                  "INFO");
    logAndCapture("    Three-cluster detection: " +
                      std::string(support_surface_ok ? "✓ SUCCESS" : "✗ FAILED"),
                  "INFO");

    if (support_surface_ok) {
        // 三墩面检测成功，进行尺寸判断
        bool width_ok = (dimensions[1] >= params_->min_pallet_width &&
                         dimensions[1] <= params_->max_pallet_width);
        bool height_ok = (dimensions[2] >= params_->min_pallet_height &&
                          dimensions[2] <= params_->max_pallet_height);
        bool length_ok = (dimensions[0] >= params_->min_pallet_length &&
                          dimensions[0] <= params_->max_pallet_length);

        logAndCapture("    Three-cluster size validation:", "INFO");
        logAndCapture("      Width:  " + std::to_string(dimensions[1]) + " m [" +
                          std::to_string(params_->min_pallet_width) + ", " +
                          std::to_string(params_->max_pallet_width) + "] - " +
                          (width_ok ? "✓" : "✗"),
                      "INFO");
        logAndCapture("      Height: " + std::to_string(dimensions[2]) + " m [" +
                          std::to_string(params_->min_pallet_height) + ", " +
                          std::to_string(params_->max_pallet_height) + "] - " +
                          (height_ok ? "✓" : "✗"),
                      "INFO");
        logAndCapture("      Length: " + std::to_string(dimensions[0]) + " m [" +
                          std::to_string(params_->min_pallet_length) + ", " +
                          std::to_string(params_->max_pallet_length) + "] - " +
                          (length_ok ? "✓" : "✗"),
                      "INFO");

        // 三墩面需要满足所有尺寸条件
        if (width_ok && height_ok && length_ok && angle_ok) {
            logAndCapture("    Three-cluster pallet validation: ✓ ACCEPTED (all conditions met)",
                          "INFO");
            return true;  // 直接返回成功
        } else {
            logAndCapture(
                "    Three-cluster pallet validation: ✗ REJECTED (size or angle conditions not "
                "met)",
                "INFO");
            return false;  // 直接返回失败
        }
    } else {
        logAndCapture("    Three-cluster support surface validation: ✗ FAILED", "INFO");
        return false;  // 直接返回失败
    }
}

// 两墩面支撑面验证
bool PalletRecognizer::validateTwoClusterSupportSurface(
    const std::vector<pcl::PointIndices> &support_cluster_indices,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &support_surface_points,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &cluster_points, const Eigen::Vector3f &dimensions,
    bool angle_ok) {
    logAndCapture("===============validateTwoClusterSupportSurface===================", "INFO");
    // 计算两个聚类的3D中心位置
    std::vector<std::pair<int, Eigen::Vector3f>> cluster_centers;

    for (size_t i = 0; i < support_cluster_indices.size(); ++i) {
        const auto &cluster = support_cluster_indices[i];
        Eigen::Vector3f center_sum = Eigen::Vector3f::Zero();
        for (int index : cluster.indices) {
            const auto &point = support_surface_points->points[index];
            center_sum += Eigen::Vector3f(point.x, point.y, point.z);
        }
        Eigen::Vector3f center = center_sum / cluster.indices.size();
        cluster_centers.push_back({static_cast<int>(i), center});
    }

    // 按Y轴位置排序
    std::sort(cluster_centers.begin(), cluster_centers.end(),
              [](const std::pair<int, Eigen::Vector3f> &a,
                 const std::pair<int, Eigen::Vector3f> &b) { return a.second.y() < b.second.y(); });

    // 计算两个墩面之间的距离
    float distance = (cluster_centers[1].second - cluster_centers[0].second).norm();

    // 估算栈板宽度：两个墩面之间的距离
    float pallet_width_estimate = distance;

    logAndCapture("    Two-cluster analysis:", "INFO");
    logAndCapture(
        "      Cluster 0 (left): Y = " + std::to_string(cluster_centers[0].second.y()) + " m",
        "INFO");
    logAndCapture(
        "      Cluster 1 (right): Y = " + std::to_string(cluster_centers[1].second.y()) + " m",
        "INFO");
    logAndCapture("      Distance between clusters: " + std::to_string(distance) + " m", "INFO");

    // 计算两个墩面连线的直线方程
    // 直线方程: (x-x1)/(x2-x1) = (y-y1)/(y2-y1) = (z-z1)/(z2-z1)
    Eigen::Vector3f p1 = cluster_centers[0].second;  // 左墩面中心
    Eigen::Vector3f p2 = cluster_centers[1].second;  // 右墩面中心
    Eigen::Vector3f direction = p2 - p1;             // 方向向量
    direction.normalize();

    // 计算cluster_points点云的Y方向边界
    float cluster_y_min = std::numeric_limits<float>::max();
    float cluster_y_max = -std::numeric_limits<float>::max();

    for (const auto &point : cluster_points->points) {
        cluster_y_min = std::min(cluster_y_min, point.y);
        cluster_y_max = std::max(cluster_y_max, point.y);
    }

    logAndCapture("    Cluster Y boundaries: [" + std::to_string(cluster_y_min) + ", " +
                      std::to_string(cluster_y_max) + "] m",
                  "INFO");

    // 计算每个墩面到cluster边界中点的距离
    float cluster_mid_y = (cluster_y_min + cluster_y_max) / 2.0f;
    float left_distance_to_mid = std::abs(cluster_centers[0].second.y() - cluster_mid_y);
    float right_distance_to_mid = std::abs(cluster_centers[1].second.y() - cluster_mid_y);

    logAndCapture("    Distance to cluster middle (Y = " + std::to_string(cluster_mid_y) + " m):",
                  "INFO");
    logAndCapture("      Left cluster: " + std::to_string(left_distance_to_mid) + " m", "INFO");
    logAndCapture("      Right cluster: " + std::to_string(right_distance_to_mid) + " m", "INFO");

    // 计算每个墩面到cluster边界的距离
    float left_distance_to_boundary =
        std::min(std::abs(cluster_centers[0].second.y() - cluster_y_min),
                 std::abs(cluster_centers[0].second.y() - cluster_y_max));
    float right_distance_to_boundary =
        std::min(std::abs(cluster_centers[1].second.y() - cluster_y_min),
                 std::abs(cluster_centers[1].second.y() - cluster_y_max));

    logAndCapture("    Distance to cluster boundaries:", "INFO");
    logAndCapture(
        "      Left cluster to boundary: " + std::to_string(left_distance_to_boundary) + " m",
        "INFO");
    logAndCapture(
        "      Right cluster to boundary: " + std::to_string(right_distance_to_boundary) + " m",
        "INFO");

    // 判断哪个墩面是中间墩面（距离cluster边界更远的）
    int middle_cluster_idx = -1;
    int side_cluster_idx = -1;

    // 计算左右墩面到边界距离的差值
    float distance_difference = std::abs(left_distance_to_boundary - right_distance_to_boundary);
    logAndCapture("      Distance difference between clusters to boundary: " +
                      std::to_string(distance_difference) + " m",
                  "INFO");

    // 声明变量，初始化为默认值
    Eigen::Vector3f middle_cluster_center = Eigen::Vector3f::Zero();
    Eigen::Vector3f side_cluster_center = Eigen::Vector3f::Zero();
    Eigen::Vector3f middle_to_side = Eigen::Vector3f::Zero();
    Eigen::Vector3f missing_cluster_center = Eigen::Vector3f::Zero();

    // 只有当距离差大于0.1m时才进行第三个墩面的推算
    if (distance_difference > 0.1f) {
        if (left_distance_to_boundary > right_distance_to_boundary) {
            middle_cluster_idx = 0;  // 左墩面是中间墩面
            side_cluster_idx = 1;    // 右墩面是侧边墩面
            logAndCapture(
                "      Middle cluster identified: LEFT cluster (farther from cluster boundary)",
                "INFO");
        } else {
            middle_cluster_idx = 1;  // 右墩面是中间墩面
            side_cluster_idx = 0;    // 左墩面是侧边墩面
            logAndCapture(
                "      Middle cluster identified: RIGHT cluster (farther from cluster boundary)",
                "INFO");
        }

        // 计算遗漏的墩面位置（基于对称性）
        middle_cluster_center = cluster_centers[middle_cluster_idx].second;
        side_cluster_center = cluster_centers[side_cluster_idx].second;

        // 计算从中间墩面到侧边墩面的向量
        middle_to_side = side_cluster_center - middle_cluster_center;

        // 遗漏的墩面应该在相反方向，距离相等（对称性）
        // 遗漏墩面 = 中间墩面 - (侧边墩面 - 中间墩面) = 2×中间墩面 - 侧边墩面
        missing_cluster_center = middle_cluster_center - middle_to_side;

        logAndCapture("      Third cluster calculation ENABLED (distance difference > 0.1m)",
                      "INFO");

        logAndCapture("    Missing support surface calculation (symmetry-based):", "INFO");
        logAndCapture("      Middle cluster center: [" + std::to_string(middle_cluster_center[0]) +
                          ", " + std::to_string(middle_cluster_center[1]) + ", " +
                          std::to_string(middle_cluster_center[2]) + "] m",
                      "INFO");
        logAndCapture("      Side cluster center: [" + std::to_string(side_cluster_center[0]) +
                          ", " + std::to_string(side_cluster_center[1]) + ", " +
                          std::to_string(side_cluster_center[2]) + "] m",
                      "INFO");
        logAndCapture("      Middle to side vector: [" + std::to_string(middle_to_side[0]) + ", " +
                          std::to_string(middle_to_side[1]) + ", " +
                          std::to_string(middle_to_side[2]) + "] m",
                      "INFO");
        logAndCapture("      Missing cluster center: [" +
                          std::to_string(missing_cluster_center[0]) + ", " +
                          std::to_string(missing_cluster_center[1]) + ", " +
                          std::to_string(missing_cluster_center[2]) + "] m",
                      "INFO");

        // 创建三个中心点的点云
        pcl::PointCloud<pcl::PointXYZ>::Ptr center_points_cloud(new pcl::PointCloud<pcl::PointXYZ>);

        // 添加中间墩面中心点
        pcl::PointXYZ middle_point;
        middle_point.x = middle_cluster_center[0];
        middle_point.y = middle_cluster_center[1];
        middle_point.z = middle_cluster_center[2];
        center_points_cloud->points.push_back(middle_point);

        // 添加侧边墩面中心点
        pcl::PointXYZ side_point;
        side_point.x = side_cluster_center[0];
        side_point.y = side_cluster_center[1];
        side_point.z = side_cluster_center[2];
        center_points_cloud->points.push_back(side_point);

        // 添加推算的遗漏墩面中心点
        pcl::PointXYZ missing_point;
        missing_point.x = missing_cluster_center[0];
        missing_point.y = missing_cluster_center[1];
        missing_point.z = missing_cluster_center[2];
        center_points_cloud->points.push_back(missing_point);

        // 设置点云属性
        center_points_cloud->width = center_points_cloud->points.size();
        center_points_cloud->height = 1;
        center_points_cloud->is_dense = true;

        logAndCapture("    Created center points cloud with " +
                          std::to_string(center_points_cloud->size()) + " points:",
                      "INFO");
        logAndCapture("      Point 0 (middle): [" + std::to_string(middle_point.x) + ", " +
                          std::to_string(middle_point.y) + ", " + std::to_string(middle_point.z) +
                          "]",
                      "INFO");
        logAndCapture("      Point 1 (side): [" + std::to_string(side_point.x) + ", " +
                          std::to_string(side_point.y) + ", " + std::to_string(side_point.z) + "]",
                      "INFO");
        logAndCapture("      Point 2 (missing): [" + std::to_string(missing_point.x) + ", " +
                          std::to_string(missing_point.y) + ", " + std::to_string(missing_point.z) +
                          "]",
                      "INFO");

        // 调试模式：保存三个中心点的点云
        if (enable_debug_) {
            std::string center_points_filename =
                debug_output_dir_ + "/" + generateTimestampedFilename("08_three_center_points.ply");
            savePointCloudToPLY(center_points_filename, center_points_cloud);
            std::string center_msg = "Debug: Saved three center points to " +
                                     center_points_filename + " (" +
                                     std::to_string(center_points_cloud->size()) + " points)";
            logAndCapture(center_msg, "INFO");
        }
    } else {
        logAndCapture("      Third cluster calculation DISABLED (distance difference <= 0.1m)",
                      "INFO");
        logAndCapture("      Using two-cluster mode without third cluster estimation", "INFO");
    }

    // 只有当启用第三个墩面推算时才设置边界点云
    if (distance_difference > 0.1f) {
        // 根据推算出的遗漏墩面位置，正确设置左右边界点云
        logAndCapture("    Setting boundary point clouds based on missing cluster position:",
                      "INFO");
        logAndCapture(
            "      Missing cluster Y: " + std::to_string(missing_cluster_center.y()) + " m",
            "INFO");
        logAndCapture("      Side cluster Y: " + std::to_string(side_cluster_center.y()) + " m",
                      "INFO");

        // 创建missing_cluster_center对应的点云（基于中心点生成一个小的点云区域）
        pcl::PointCloud<pcl::PointXYZ>::Ptr missing_cluster_points(
            new pcl::PointCloud<pcl::PointXYZ>);
        float point_spacing = 0.02f;  // 1cm的点云间距
        int grid_size = 3;            // 5x5的点云网格

        for (int i = -grid_size / 2; i <= grid_size / 2; ++i) {
            for (int j = -grid_size / 2; j <= grid_size / 2; ++j) {
                pcl::PointXYZ point;
                point.x = missing_cluster_center[0] + i * point_spacing;
                point.y = missing_cluster_center[1] + j * point_spacing;
                point.z = missing_cluster_center[2];
                missing_cluster_points->points.push_back(point);
            }
        }
        missing_cluster_points->width = missing_cluster_points->points.size();
        missing_cluster_points->height = 1;
        missing_cluster_points->is_dense = true;

        logAndCapture("      Generated missing cluster point cloud: " +
                          std::to_string(missing_cluster_points->size()) + " points",
                      "INFO");

        if (missing_cluster_center.y() > side_cluster_center.y()) {
            // missing_cluster_center在右侧，应该作为右边界
            logAndCapture("      Missing cluster is on the RIGHT side (Y=" +
                              std::to_string(missing_cluster_center.y()) +
                              " > side_cluster Y=" + std::to_string(side_cluster_center.y()) + ")",
                          "INFO");
            logAndCapture(
                "      Setting missing cluster as right boundary, side cluster as left boundary",
                "INFO");

            // 将missing_cluster_center对应的点云设置为右边界
            *left_boundary_points_ = *missing_cluster_points;

            // 保持左边界不变（使用现有的side_cluster对应的点云）
        } else {
            // missing_cluster_center在左侧，应该作为左边界
            logAndCapture("      Missing cluster is on the LEFT side (Y=" +
                              std::to_string(missing_cluster_center.y()) +
                              " <= side_cluster Y=" + std::to_string(side_cluster_center.y()) + ")",
                          "INFO");
            logAndCapture(
                "      Setting missing cluster as left boundary, side cluster as right boundary",
                "INFO");

            // 将missing_cluster_center对应的点云设置为左边界
            *right_boundary_points_ = *missing_cluster_points;

            // 保持右边界不变（使用现有的side_cluster对应的点云）
        }
    } else {
        logAndCapture("    Skipping boundary point cloud setup (using original two clusters)",
                      "INFO");
    }

    // 对于两个墩面的情况，放宽验证条件
    // 检查距离是否在合理范围内（允许更大的误差）
    bool distance_ok = (pallet_width_estimate >= params_->min_pallet_width * 0.5f &&
                        pallet_width_estimate <= params_->max_pallet_width * 0.5f);

    logAndCapture("    Two-cluster distance validation: " + std::string(distance_ok ? "✓" : "✗"),
                  "INFO");
    logAndCapture("      Estimated width: " + std::to_string(pallet_width_estimate) + " m", "INFO");
    logAndCapture("      Valid range: [" + std::to_string(params_->min_pallet_width * 0.5f) + ", " +
                      std::to_string(params_->max_pallet_width * 0.5f) + "] m",
                  "INFO");

    // 添加角度判断：计算两个墩面中心点连线的垂直方向角度
    logAndCapture("    Two-cluster angle validation:", "INFO");
    logAndCapture("      Direction vector between clusters: [" + std::to_string(direction[0]) +
                      ", " + std::to_string(direction[1]) + ", " + std::to_string(direction[2]) +
                      "]",
                  "INFO");

    // 计算两个墩面中心点连线的垂直方向角度yaw_support
    // 垂直方向 = 方向向量的垂直方向（在XY平面上）
    float yaw_support = 0.0f;

    // 计算方向向量在XY平面上的投影
    Eigen::Vector3f direction_xy = direction;
    direction_xy[2] = 0.0f;  // 忽略Z分量

    if (direction_xy.norm() > 0.001f) {  // 避免除零
        direction_xy.normalize();

        // 计算垂直方向向量（逆时针旋转90度）
        Eigen::Vector3f perpendicular_direction(-direction_xy[1], direction_xy[0], 0.0f);

        // 计算垂直方向与X轴的夹角
        float cos_yaw_support = perpendicular_direction.dot(Eigen::Vector3f::UnitX());
        float sin_yaw_support = perpendicular_direction.dot(Eigen::Vector3f::UnitY());

        // 使用atan2计算yaw_support角，范围[-π, π]
        yaw_support = std::atan2(sin_yaw_support, cos_yaw_support);

        // 将yaw_support角约束在[-90°, 90°]范围内
        if (yaw_support > M_PI / 2.0f) {
            yaw_support -= M_PI;  // 如果yaw_support > 90°，减去180°
        } else if (yaw_support < -M_PI / 2.0f) {
            yaw_support += M_PI;  // 如果yaw_support < -90°，加上180°
        }

    } else {
        logAndCapture("      Direction vector is nearly vertical, yaw_support angle set to 0",
                      "INFO");
        yaw_support = 0.0f;
    }

    // 比较yaw_support和前面计算的yaw角的角度差
    float yaw_difference = std::abs(yaw_support - result->orientation[2]);
    // 将角度差约束在[0, π]范围内
    if (yaw_difference > M_PI) {
        yaw_difference = 2.0f * M_PI - yaw_difference;
    }

    float max_yaw_difference = M_PI / 18.0f;  // 10度 = π/18弧度
    bool angle_difference_ok = yaw_difference <= max_yaw_difference;

    logAndCapture("      Angle comparison:", "INFO");
    logAndCapture("        Yaw from plane: " + std::to_string(result->orientation[2]) + " rad (" +
                      std::to_string(result->orientation[2] * 180.0f / M_PI) + " deg)",
                  "INFO");
    logAndCapture("        Yaw from support: " + std::to_string(yaw_support) + " rad (" +
                      std::to_string(yaw_support * 180.0f / M_PI) + " deg)",
                  "INFO");
    logAndCapture("        Yaw difference: " + std::to_string(yaw_difference) + " rad (" +
                      std::to_string(yaw_difference * 180.0f / M_PI) + " deg)",
                  "INFO");
    logAndCapture("        Max allowed difference: " + std::to_string(max_yaw_difference) +
                      " rad (" + std::to_string(max_yaw_difference * 180.0f / M_PI) + " deg)",
                  "INFO");
    logAndCapture(
        "        Angle difference validation: " + std::string(angle_difference_ok ? "✓" : "✗"),
        "INFO");

    // 对于两个墩面的情况，设置support_surface_ok为true（需要同时满足距离和角度条件）
    bool support_surface_ok = distance_ok && angle_difference_ok;
    logAndCapture("    Two-cluster support surface validation: " +
                      std::string(support_surface_ok ? "✓" : "✗") +
                      " (2 clusters with valid distance and angle)",
                  "INFO");

    if (support_surface_ok) {
        // 二墩面检测成功，进行放宽的尺寸判断
        // 二墩面放宽width_ok条件（允许更大的误差）
        bool width_ok = (dimensions[1] >= params_->min_pallet_width * 0.5f &&
                         dimensions[1] <= params_->max_pallet_width);
        bool height_ok = (dimensions[2] >= params_->min_pallet_height &&
                          dimensions[2] <= params_->max_pallet_height);
        bool length_ok = (dimensions[0] >= params_->min_pallet_length * 0.5f &&
                          dimensions[0] <= params_->max_pallet_length * 1.5f);

        logAndCapture("    Two-cluster size validation (relaxed):", "INFO");
        logAndCapture("      Width (relaxed):  " + std::to_string(dimensions[1]) + " m [" +
                          std::to_string(params_->min_pallet_width * 0.5f) + ", " +
                          std::to_string(params_->max_pallet_width * 1.5f) + "] - " +
                          (width_ok ? "✓" : "✗"),
                      "INFO");
        logAndCapture("      Height: " + std::to_string(dimensions[2]) + " m [" +
                          std::to_string(params_->min_pallet_height) + ", " +
                          std::to_string(params_->max_pallet_height) + "] - " +
                          (height_ok ? "✓" : "✗"),
                      "INFO");
        logAndCapture("      Length (relaxed): " + std::to_string(dimensions[0]) + " m [" +
                          std::to_string(params_->min_pallet_length * 0.5f) + ", " +
                          std::to_string(params_->max_pallet_length * 1.5f) + "] - " +
                          (length_ok ? "✓" : "✗"),
                      "INFO");

        // 二墩面需要满足放宽的尺寸条件和角度条件
        if (width_ok && height_ok && length_ok && angle_ok) {
            logAndCapture("    Two-cluster pallet validation: ✓ ACCEPTED (relaxed conditions met)",
                          "INFO");
            return true;  // 直接返回成功
        } else {
            logAndCapture(
                "    Two-cluster pallet validation: ✗ REJECTED (relaxed conditions not met)",
                "INFO");
            return false;  // 直接返回失败
        }
    } else {
        logAndCapture("    Two-cluster support surface validation: ✗ FAILED", "INFO");
        return false;  // 直接返回失败
    }
}

// 增强的日志保存函数实现
void PalletRecognizer::saveDetectionLogs(const PalletDetectionResult_Ptr &result) {
    if (!enable_debug_ || current_log_filename_.empty()) {
        return;
    }

    try {
        std::ofstream log_file(current_log_filename_);
        if (!log_file.is_open()) {
            logAndCapture("Failed to open log file for writing: " + current_log_filename_, "ERROR");
            return;
        }

        // 写入日志头信息
        log_file << "栈板检测完整分析日志" << std::endl;
        log_file << "==========================================" << std::endl;
        log_file << "日志文件: " << current_log_filename_ << std::endl;
        log_file << std::endl;

        // 写入检测结果摘要
        log_file << "【检测结果摘要】" << std::endl;
        log_file << "检测状态: " << (result->is_detected ? "✓ 成功检测到栈板" : "✗ 未检测到栈板")
                 << std::endl;
        if (result->is_detected) {
            log_file << "置信度: " << result->confidence << std::endl;
            log_file << "中心位置: [" << result->center_point[0] << ", " << result->center_point[1]
                     << ", " << result->center_point[2] << "] 米" << std::endl;
            log_file << "栈板尺寸: [" << result->dimensions[0] << " x " << result->dimensions[1]
                     << " x " << result->dimensions[2] << "] 米" << std::endl;
            log_file << "朝向角度: roll=" << result->orientation[0]
                     << ", pitch=" << result->orientation[1] << ", yaw=" << result->orientation[2]
                     << " 弧度" << std::endl;
        }
        log_file << std::endl;

        // 写入性能统计
        log_file << "【性能统计】" << std::endl;
        log_file << "总执行时间: " << result->total_time << " 毫秒" << std::endl;
        log_file << "各步骤耗时:" << std::endl;
        for (const auto &timing : result->timing_stats) {
            log_file << "  " << timing.first << ": " << timing.second << " ms" << std::endl;
        }
        log_file << std::endl;

        // 写入检测过程信息
        log_file << "【检测过程信息】" << std::endl;
        log_file << "三墩面检测: " << (result->three_cluster_success ? "✓ 成功" : "✗ 失败")
                 << std::endl;
        log_file << "两墩面检测: " << (result->two_cluster_success ? "✓ 成功" : "✗ 失败")
                 << std::endl;
        if (result->filled_pallet_points && !result->filled_pallet_points->empty()) {
            log_file << "点云填充: ✓ 成功 (" << result->filled_pallet_points->size() << " 个点)"
                     << std::endl;
        } else {
            log_file << "点云填充: ✗ 失败或未启用" << std::endl;
        }
        log_file << std::endl;

        // 写入算法参数信息
        log_file << "【算法参数信息】" << std::endl;
        log_file << "ROI区域: X[" << params_->roi_x_min << ", " << params_->roi_x_max << "], Y["
                 << params_->roi_y_min << ", " << params_->roi_y_max << "], Z["
                 << params_->roi_z_min << ", " << params_->roi_z_max << "] 米" << std::endl;
        log_file << "聚类参数: 容差=" << params_->cluster_tolerance
                 << "m, 最小点数=" << params_->min_cluster_size
                 << ", 最大点数=" << params_->max_cluster_size << std::endl;
        log_file << "栈板尺寸范围: 宽度[" << params_->min_pallet_width << ", "
                 << params_->max_pallet_width << "], 长度[" << params_->min_pallet_length << ", "
                 << params_->max_pallet_length << "], 高度[" << params_->min_pallet_height << ", "
                 << params_->max_pallet_height << "] 米" << std::endl;
        log_file << "墩面高度范围: [" << params_->pallet_support_height_min << ", "
                 << params_->pallet_support_height_max << "] 米" << std::endl;
        log_file << std::endl;

        // 写入算法内部LOG信息
        log_file << "【算法内部LOG信息】" << std::endl;
        if (!log_buffer_.empty()) {
            for (const auto &log_entry : log_buffer_) {
                log_file << log_entry << std::endl;
            }
        } else {
            log_file << "无日志信息" << std::endl;
        }
        log_file << std::endl;

        // 写入算法关键步骤信息
        log_file << "【算法关键步骤信息】" << std::endl;
        log_file << "1. 点云坐标变换 - 6DOF变换完成" << std::endl;
        log_file << "2. ROI区域提取完成" << std::endl;
        log_file << "3. 点云聚类和栈板筛选完成" << std::endl;
        log_file << "4. 栈板候选验证完成" << std::endl;
        log_file << "5. 墩面检测验证完成" << std::endl;
        if (result->is_detected) {
            log_file << "6. 点云填充完成" << std::endl;
        }
        log_file << std::endl;

        // 添加结束标记
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        log_file << "检测结束时间: " << std::ctime(&time_t);
        log_file << "=============== 栈板检测日志结束 ===============" << std::endl;

        log_file.close();
        logAndCapture("Enhanced detection logs saved to: " + current_log_filename_, "INFO");

    } catch (const std::exception &e) {
        logAndCapture("Error saving detection logs: " + std::string(e.what()), "ERROR");
    }
}

// 日志输出和捕获辅助函数
void PalletRecognizer::logAndCapture(const std::string &message, const std::string &level) {
    // 根据设置决定是否输出到控制台
    if (enable_console_output_) {
        if (level == "INFO") {
            LOG(INFO) << message;
        } else if (level == "WARNING") {
            LOG(WARNING) << message;
        } else if (level == "ERROR") {
            LOG(ERROR) << message;
        }
    }

    // 同时保存到日志缓冲区（如果调试模式开启）
    if (enable_debug_) {
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        auto ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;

        std::stringstream ss;
        ss << "[" << std::put_time(std::localtime(&time_t), "%H:%M:%S") << "." << std::setfill('0')
           << std::setw(3) << ms.count() << "] [" << level << "] " << message;

        log_buffer_.push_back(ss.str());
    }
}

}  // namespace sros
