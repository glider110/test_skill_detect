#include "robust_obstacle_detector.h"
#include <glog/logging.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/ply_io.h>
#include <pcl/kdtree/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <iomanip>
#include "base/time.h"
#include "quat_euler.hpp"

namespace algorithm {

// 辅助函数：将浮点数格式化为4位有效数字
static std::string formatTo4SignificantDigits(float value) {
    std::ostringstream oss;
    oss << std::setprecision(4) << std::defaultfloat << value;
    return oss.str();
}

RobustObstacleDetector::RobustObstacleDetector()
    : internal_cloud_(new pcl::PointCloud<pcl::PointXYZ>),
      calibration_cloud_(new pcl::PointCloud<pcl::PointXYZ>),
      calibration_cloud_display_(new pcl::PointCloud<pcl::PointXYZ>),
      cloud_downsampled_(new pcl::PointCloud<pcl::PointXYZ>),
      cloud_downsampled_display_(new pcl::PointCloud<pcl::PointXYZ>),
      cloud_obstacle_(new pcl::PointCloud<pcl::PointXYZ>),
      cloud_height_filtered_(new pcl::PointCloud<pcl::PointXYZ>),
      cloud_postprocessed_(new pcl::PointCloud<pcl::PointXYZ>) {}

RobustObstacleDetector::~RobustObstacleDetector() {}

void RobustObstacleDetector::setParams(float min_height, float max_height, float max_dist,
                                       float ground_threshold) {
    min_height_ = min_height;
    max_height_ = max_height;
    max_dist_ = max_dist;
    ground_threshold_ = ground_threshold;
}

void RobustObstacleDetector::setSensorPose(float roll, float pitch, float z_height) {
    roll_ = roll;
    pitch_ = pitch;
    z_height_ = z_height;
    calibration_set_ = true;
}

void RobustObstacleDetector::setCalibrationOffset(float roll_deg, float pitch_deg, float height) {
    calib_offset_.delta_roll = roll_deg * M_PI / 180.0f;  // 转换为弧度
    calib_offset_.delta_pitch = pitch_deg * M_PI / 180.0f;  // 转换为弧度
    calib_offset_.delta_height = height;
    calib_offset_.is_valid = true;
    
    // 根据标定偏移计算平面模型
    // 理想地面的法向量是 (0, 0, 1)，经过 roll 和 pitch 旋转后
    // 使用旋转矩阵计算新的法向量
    float roll_rad = calib_offset_.delta_roll;
    float pitch_rad = calib_offset_.delta_pitch;
    
    // 计算旋转后的法向量 (a, b, c)
    // 先绕 X 轴旋转 roll，再绕 Y 轴旋转 pitch
    float a = -std::sin(pitch_rad);
    float b = std::sin(roll_rad) * std::cos(pitch_rad);
    float c = std::cos(roll_rad) * std::cos(pitch_rad);
    
    // 确保法向量指向正 Z 方向
    if (c < 0) {
        a = -a;
        b = -b;
        c = -c;
    }
    
    // 根据高度偏移计算 d
    // 平面方程: ax + by + cz + d = 0
    // 在原点 (0, 0, 0) 处，到平面的距离是 -d/c
    // 如果高度偏移是 delta_height，那么 d = -c * delta_height
    float d = -c * calib_offset_.delta_height;
    
    // 更新缓存的标定结果
    last_calib_offset_ = calib_offset_;
    last_plane_model_ = Eigen::Vector4f(a, b, c, d);
    has_last_calibration_ = true;
    
    LOG(INFO) << "[" << sensor_name_ << "] Calibration offset set from config: "
              << "roll=" << formatTo4SignificantDigits(roll_deg) << " deg, "
              << "pitch=" << formatTo4SignificantDigits(pitch_deg) << " deg, "
              << "height=" << formatTo4SignificantDigits(height) << " m";
}

void RobustObstacleDetector::detect(const std::vector<StereoPoint> &input_points,
                                    sros::StdPoints &output_obstacles) {
    LOG_EVERY_N(INFO, log_freq_detection_cycle_)
        << "================= Starting Robust Obstacle Detection [" << sensor_name_
        << "] ================";
    if (input_points.empty()) return;
    uint64_t start_time = base::getTimeInMs();
    internal_cloud_->clear();
    cloud_downsampled_->clear();
    cloud_downsampled_display_->clear();
    cloud_obstacle_->clear();
    cloud_height_filtered_->clear();
    cloud_postprocessed_->clear();
    output_obstacles.clear();
    ground_points_.clear();
    display_points_.clear();
    calibration_cloud_->clear();
    calibration_cloud_display_->clear();

    Eigen::Affine3f transform = Eigen::Affine3f::Identity();
    if (calibration_set_) {
        Eigen::Quaternionf q;
        EulerToQuaternion(0.0, roll_, pitch_, q);
        transform.linear() = q.toRotationMatrix();
        transform.translation() = Eigen::Vector3f(0, 0, z_height_);
    }

    convertAndFilterInput(input_points, transform);

    LOG_EVERY_N(INFO, log_freq_detection_cycle_)
        << "Preprocess+Filter loop cost [" << sensor_name_
        << "]: " << base::getTimeInMs() - start_time << " ms";

    // Calibration will be performed at the beginning of detect(internal_cloud_, output_obstacles)
    detect(internal_cloud_, output_obstacles);

    LOG_EVERY_N(INFO, log_freq_detection_cycle_)
        << "total detect loop cost [" << sensor_name_ << "]: " << base::getTimeInMs() - start_time
        << " ms";
    if (save_debug_clouds_) {
        saveDebugClouds();
    }
    LOG_EVERY_N(INFO, log_freq_detection_cycle_)
        << "================= End Robust Obstacle Detection  [" << sensor_name_
        << "]================";
}

bool RobustObstacleDetector::detectFromFile(const std::string &file_path,
                                            sros::StdPoints &output_obstacles) {
    uint64_t start_read = base::getTimeInMs();
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);

    if (file_path.find(".ply") != std::string::npos) {
        if (pcl::io::loadPLYFile<pcl::PointXYZ>(file_path, *cloud) == -1) {
            LOG(ERROR) << "Couldn't read file " << file_path;
            return false;
        }
    } else if (file_path.find(".txt") != std::string::npos) {
        std::ifstream file(file_path);
        if (!file.is_open()) {
            LOG(ERROR) << "Couldn't open file " << file_path;
            return false;
        }
        std::string line;
        while (std::getline(file, line)) {
            std::stringstream ss(line);
            float x, y, z;
            if (ss >> x >> y >> z) {
                cloud->push_back(pcl::PointXYZ(x, y, z));
            }
        }
        file.close();
    } else {
        LOG(ERROR) << "Unsupported file format: " << file_path;
        return false;
    }
    LOG(INFO) << "Read file cost: " << base::getTimeInMs() - start_read << " ms";

    detect(cloud, output_obstacles);
    return true;
}

void RobustObstacleDetector::detect(const pcl::PointCloud<pcl::PointXYZ>::Ptr &input_cloud,
                                    sros::StdPoints &output_obstacles) {
    uint64_t start_time = base::getTimeInMs();
    if (input_cloud->empty()) return;
    // LOG_EVERY_N(INFO, 20) << "Input cloud size (preprocessed): " << input_cloud->size();

    cloud_downsampled_->clear();
    cloud_downsampled_display_->clear();
    cloud_obstacle_->clear();
    cloud_height_filtered_->clear();
    cloud_postprocessed_->clear();
    calibration_cloud_display_->clear();

    downsampleCloud(input_cloud, cloud_downsampled_);
    // LOG_EVERY_N(INFO, 20) << "After downsampleCloud size: " << cloud_downsampled_->size();

    // Update display_points_ with downsampled cloud to save memory
    // 为了显示更流畅,进行下采样的点云再次下采样
    if (cloud_downsampled_->points.size()>10) {
        pcl::VoxelGrid<pcl::PointXYZ> filter_voxel;
        filter_voxel.setInputCloud(cloud_downsampled_);
        filter_voxel.setLeafSize(0.02f, 0.02f, 0.02f);
        filter_voxel.filter(*cloud_downsampled_display_);
    }

    std::vector<Eigen::Vector3f> downsampled_points;
    downsampled_points.reserve(cloud_downsampled_display_->size());
    for (const auto &pt : cloud_downsampled_display_->points) {
        downsampled_points.push_back(Eigen::Vector3f(pt.x, pt.y, pt.z));
    }
    display_points_["cloud_downsampled"] = downsampled_points;

    if (cloud_downsampled_->size() < 10) return;

    // Update display_points_ with calibration cloud
    // 为了显示流畅，对标定后的点云进行下采样
    if (calibration_cloud_->points.size()>10) {
        pcl::VoxelGrid<pcl::PointXYZ> filter_voxel;
        filter_voxel.setInputCloud(calibration_cloud_);
        filter_voxel.setLeafSize(0.02f, 0.02f, 0.02f);
        filter_voxel.filter(*calibration_cloud_display_);
    }

    std::vector<Eigen::Vector3f> calibration_points;
    calibration_points.reserve(calibration_cloud_display_->size());
    for (const auto &pt : calibration_cloud_display_->points) {
        calibration_points.push_back(Eigen::Vector3f(pt.x, pt.y, pt.z));
    }
    display_points_["calibration_cloud"] = calibration_points;

    // Perform calibration at the beginning of obstacle detection using calibration_cloud_
    Eigen::Vector4f plane_model;
    if (calibration_cloud_->size() >= 10) {
        performCalibration(calibration_cloud_, plane_model);
    } else {
        // Calibration cloud too small, skip calibration
        LOG_EVERY_N(WARNING, log_freq_warning_)
            << "[" << sensor_name_ << "] Calibration cloud too small ("
            << calibration_cloud_->size() << " points), skipping calibration.";
        // Use default plane model if no previous calibration available
        if (has_last_calibration_) {
            plane_model = last_plane_model_;
            calib_offset_ = last_calib_offset_;
        } else {
            plane_model = Eigen::Vector4f(0.0f, 0.0f, 1.0f, 0.0f);
            calib_offset_ = CalibrationOffset();
        }
    }

    uint64_t start_extract = base::getTimeInMs();

    // Extract Non-Ground Points
    extractObstacles(cloud_downsampled_, plane_model, cloud_obstacle_);
    // LOG_EVERY_N(INFO, 20) << "After extractObstacles size: " << cloud_obstacle_->size();

    std::vector<Eigen::Vector3f> obstacle_points;
    obstacle_points.reserve(cloud_obstacle_->size());
    for (const auto &pt : cloud_obstacle_->points) {
        obstacle_points.push_back(Eigen::Vector3f(pt.x, pt.y, pt.z));
    }
    display_points_["cloud_obstacle"] = obstacle_points;

    // 6. Filter Obstacles by Height
    filterObstaclesByHeight(cloud_obstacle_, plane_model, cloud_height_filtered_);
    // LOG_EVERY_N(INFO, 20) << "After filterObstaclesByHeight size: " <<
    // cloud_height_filtered_->size();

    if (cloud_height_filtered_->empty()) return;

    // Convert to StdPoints
    output_obstacles.reserve(cloud_height_filtered_->size());
    for (const auto &pt : cloud_height_filtered_->points) {
        output_obstacles.push_back(Eigen::Vector3f(pt.x, pt.y, pt.z));
    }

    // Update display_points_
    display_points_["cloud_postprocessed"] = output_obstacles;

    float roll_deg_offset = calib_offset_.delta_roll * 180.0f / M_PI;
    float pitch_deg_offset = calib_offset_.delta_pitch * 180.0f / M_PI;
    LOG_EVERY_N(INFO, log_freq_calibration_offset_) << "[" << sensor_name_ << "] Calibration Offset: "
    << "roll: " << formatTo4SignificantDigits(roll_deg_offset) << " deg, "
    << "pitch: " << formatTo4SignificantDigits(pitch_deg_offset) << " deg, "
    << "height: " << formatTo4SignificantDigits(calib_offset_.delta_height) << " m";

    // LOG_EVERY_N(INFO, 20) << "Obstacle extraction cost: " << base::getTimeInMs() - start_extract
    // << " ms"; LOG_EVERY_N(INFO, 20) << "Total detect cost: " << base::getTimeInMs() - start_time
    // << " ms";
}

void RobustObstacleDetector::downsampleCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr &input_cloud,
                                             pcl::PointCloud<pcl::PointXYZ>::Ptr &output_cloud) {
    uint64_t start = base::getTimeInMs();

    // 分层高度阈值 (单位: 米)
    const float height_low_threshold = 0.03f;  // 30mm
    const float height_mid_threshold = 0.15f;  // 150mm

    // 创建三个高度层的点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_low(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_mid(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_high(new pcl::PointCloud<pcl::PointXYZ>);

    // 按高度分层
    for (const auto &pt : input_cloud->points) {
        if (pt.z <= height_low_threshold) {
            cloud_low->push_back(pt);
        } else if (pt.z <= height_mid_threshold) {
            cloud_mid->push_back(pt);
        } else {
            cloud_high->push_back(pt);
        }
    }

    // 低层下采样 (细粒度) - 分段处理：x > 1.8m的点往下压1度
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_low_sampled(new pcl::PointCloud<pcl::PointXYZ>);
    if (!cloud_low->empty()) {
        // 对cloud_low进行分段处理：x > 1.8m的点往下压1度
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_low_processed(new pcl::PointCloud<pcl::PointXYZ>);
        cloud_low_processed->reserve(cloud_low->size());

        const float distance_threshold = 2.0f;                // 1.8m距离阈值
        const float pitch_down_angle = 1.0f * M_PI / 180.0f;  // 1度转换为弧度

        for (const auto &pt : cloud_low->points) {
            pcl::PointXYZ processed_pt = pt;

            // 对于x > 1.8m的点，往下压1度
            if (pt.x > distance_threshold) {
                // 计算1度对应的下降量：tan(1°) * (x - 1.8)
                // 或者使用固定下降量：tan(1°) * x
                float drop_distance = std::tan(pitch_down_angle) * pt.x;
                processed_pt.z -= drop_distance;
            }
            // x <= 1.8m的点保持不变

            cloud_low_processed->push_back(processed_pt);
        }

        pcl::VoxelGrid<pcl::PointXYZ> voxel_low;
        voxel_low.setInputCloud(cloud_low_processed);
        voxel_low.setLeafSize(0.02f, 0.02f, 0.01f);  // 细粒度采样
        voxel_low.filter(*cloud_low_sampled);
    }

    // 中层下采样 (中等粒度)
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_mid_sampled(new pcl::PointCloud<pcl::PointXYZ>);
    if (!cloud_mid->empty()) {
        pcl::VoxelGrid<pcl::PointXYZ> voxel_mid;
        voxel_mid.setInputCloud(cloud_mid);
        voxel_mid.setLeafSize(0.025f, 0.05f, 0.005f);  // 中等粒度采样
        voxel_mid.filter(*cloud_mid_sampled);
    }

    // 高层下采样 (粗粒度)
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_high_sampled(new pcl::PointCloud<pcl::PointXYZ>);
    if (!cloud_high->empty()) {
        pcl::VoxelGrid<pcl::PointXYZ> voxel_high;
        voxel_high.setInputCloud(cloud_high);
        voxel_high.setLeafSize(0.03f, 0.03f, 0.01f);  // 粗粒度采样
        voxel_high.filter(*cloud_high_sampled);
    }

    // 合并三层结果
    output_cloud->clear();
    *output_cloud += *cloud_low_sampled;
    *output_cloud += *cloud_mid_sampled;
    *output_cloud += *cloud_high_sampled;

    LOG_EVERY_N(INFO, log_freq_downsampling_)
        << "[" << sensor_name_ << "] Layered downsampling: "
        << "low(" << cloud_low->size() << "->" << cloud_low_sampled->size() << "), "
        << "mid(" << cloud_mid->size() << "->" << cloud_mid_sampled->size() << "), "
        << "high(" << cloud_high->size() << "->" << cloud_high_sampled->size() << "), "
        << "total(" << input_cloud->size() << "->" << output_cloud->size() << ")";

    // LOG(INFO) << "downsampleCloud cost: " << base::getTimeInMs() - start << " ms";
}

void RobustObstacleDetector::extractObstacles(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud_filtered, const Eigen::Vector4f &plane_model,
    pcl::PointCloud<pcl::PointXYZ>::Ptr &obstacle_cloud) {
    uint64_t start = base::getTimeInMs();
    float a = plane_model[0];
    float b = plane_model[1];
    float c = plane_model[2];
    float d = plane_model[3];

    pcl::IndicesPtr full_inliers(new std::vector<int>);
    for (size_t i = 0; i < cloud_filtered->size(); ++i) {
        const auto &pt = cloud_filtered->points[i];
        float dist = std::abs(a * pt.x + b * pt.y + c * pt.z + d);
        if (dist < ground_threshold_) {
            full_inliers->push_back(i);
            // Debug: collect ground points
            ground_points_.push_back(Eigen::Vector3f(pt.x, pt.y, pt.z));
        }
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr raw_obstacle_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::ExtractIndices<pcl::PointXYZ> extract;
    extract.setInputCloud(cloud_filtered);
    extract.setIndices(full_inliers);
    extract.setNegative(true);  // Get points that are NOT ground
    extract.filter(*raw_obstacle_cloud);

    // 聚类分析：区分一般障碍物和贴地小障碍物
    if (!raw_obstacle_cloud->empty()) {
        clusterAndFilterObstacles(raw_obstacle_cloud, plane_model, obstacle_cloud);
    }

    // LOG(INFO) << "extractObstacles cost: " << base::getTimeInMs() - start << " ms";
}

void RobustObstacleDetector::clusterAndFilterObstacles(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &raw_obstacle_cloud,
    const Eigen::Vector4f &plane_model,
    pcl::PointCloud<pcl::PointXYZ>::Ptr &filtered_obstacle_cloud) {
    uint64_t start = base::getTimeInMs();

    float a = plane_model[0];
    float b = plane_model[1];
    float c = plane_model[2];
    float d = plane_model[3];

    // 分层处理：分别处理贴地面的点和较高的点
    pcl::PointCloud<pcl::PointXYZ>::Ptr near_ground_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr elevated_cloud(new pcl::PointCloud<pcl::PointXYZ>);

    const float ground_proximity_threshold = 0.08f;  // 8cm以内视为贴地面

    // 按到地面的距离分层
    for (const auto &pt : raw_obstacle_cloud->points) {
        float dist_to_ground = std::abs(a * pt.x + b * pt.y + c * pt.z + d);
        if (dist_to_ground <= ground_proximity_threshold) {
            near_ground_cloud->push_back(pt);
        } else {
            elevated_cloud->push_back(pt);
        }
    }

    // 处理贴地面的点：使用聚类分析筛选小障碍物
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_near_ground(new pcl::PointCloud<pcl::PointXYZ>);
    if (!near_ground_cloud->empty()) {
        filterSmallObstaclesByRadius(near_ground_cloud, filtered_near_ground);
    }

    // 合并结果：所有较高的点 + 筛选后的贴地面小障碍物
    filtered_obstacle_cloud->clear();
    *filtered_obstacle_cloud += *elevated_cloud;
    *filtered_obstacle_cloud += *filtered_near_ground;

    LOG_EVERY_N(INFO, log_freq_cluster_) << "[" << sensor_name_ << "] Cluster filtering: "
                                         << "raw(" << raw_obstacle_cloud->size() << ") -> "
                                         << "near_ground(" << near_ground_cloud->size() << " -> "
                                         << filtered_near_ground->size() << "), "
                                         << "elevated(" << elevated_cloud->size() << "), "
                                         << "total(" << filtered_obstacle_cloud->size() << ")";

    // LOG(INFO) << "clusterAndFilterObstacles cost: " << base::getTimeInMs() - start << " ms";
}

void RobustObstacleDetector::filterSmallObstaclesByRadius(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &input_cloud,
    pcl::PointCloud<pcl::PointXYZ>::Ptr &output_cloud) {
    if (input_cloud->empty()) return;

    const float search_radius = 0.06f;  // 5cm半径
    const int min_neighbors = 10;       // 至少5个邻居点

    // 构建KdTree用于半径搜索
    pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
    kdtree.setInputCloud(input_cloud);

    output_cloud->clear();
    output_cloud->reserve(input_cloud->size());

    // 对每个点进行半径搜索
    for (size_t i = 0; i < input_cloud->points.size(); ++i) {
        const auto &search_point = input_cloud->points[i];

        std::vector<int> point_indices;
        std::vector<float> point_distances;

        // 半径搜索
        int found_neighbors =
            kdtree.radiusSearch(search_point, search_radius, point_indices, point_distances);

        // 如果邻居点数量满足要求，则认为是有效的小障碍物
        if (found_neighbors >= min_neighbors) {
            output_cloud->push_back(search_point);
        }
    }
}

void RobustObstacleDetector::filterObstaclesByHeight(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &obstacle_cloud, const Eigen::Vector4f &plane_model,
    pcl::PointCloud<pcl::PointXYZ>::Ptr &final_obstacles) {
    uint64_t start = base::getTimeInMs();
    float a = plane_model[0];
    float b = plane_model[1];
    float c = plane_model[2];
    float d = plane_model[3];

    Eigen::Matrix3f rot_correct =
        (Eigen::AngleAxisf(-calib_offset_.delta_roll, Eigen::Vector3f::UnitX()) *
         Eigen::AngleAxisf(-calib_offset_.delta_pitch, Eigen::Vector3f::UnitY()))
            .toRotationMatrix();

    float threshold_min_height = 0.0f;
    for (const auto &pt : obstacle_cloud->points) {
        float dist = a * pt.x + b * pt.y + c * pt.z + d;
        if (pt.x > 1.5)  //对于1.5m 以外的点，阈值加大，防止扫地面
            threshold_min_height = min_height_ + 0.03;
        else
            threshold_min_height = min_height_;

        if (dist > threshold_min_height && dist < max_height_) {
            // Apply full rotation correction to align ground to XY plane
            Eigen::Vector3f p(pt.x, pt.y, pt.z);
            Eigen::Vector3f p_rot = rot_correct * p;
            pcl::PointXYZ pt_corrected;
            pt_corrected.x = p_rot.x();
            pt_corrected.y = p_rot.y();
            // dist is the distance to the plane, which effectively applies the height correction
            // (delta_height) making the ground plane Z=0.
            pt_corrected.z = dist;
            final_obstacles->push_back(pt_corrected);
        }
    }
    // LOG(INFO) << "filterObstaclesByHeight cost: " << base::getTimeInMs() - start << " ms";
}

bool RobustObstacleDetector::performCalibration(const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud,
                                                Eigen::Vector4f &plane_model) {
    uint64_t start_calib = base::getTimeInMs();
    double current_time = base::getTimeInMs() / 1000.0;  // Convert to seconds

    // Determine if calibration should be performed
    bool should_calibrate = false;
    bool is_manual_trigger = false;

    if (use_interval_calibration_) {
        // Interval mode: check time interval
        should_calibrate = (current_time - last_calibration_time_) >= calibration_interval_;
    } else {
        // Manual trigger mode: check single trigger flag
        should_calibrate = trigger_single_calibration_;
        if (should_calibrate) {
            is_manual_trigger = true;
            trigger_single_calibration_ = false;  // Reset flag after use
        }
    }

    // If not time to calibrate and we have last calibration, use it
    if (!should_calibrate && has_last_calibration_) {
        plane_model = last_plane_model_;
        calib_offset_ = last_calib_offset_;
        return true;
    }

    // First time calibration: force calibration regardless of mode
    if (!has_last_calibration_) {
        should_calibrate = true;
    }

    // Perform calibration
    if (should_calibrate) {
        if (estimateCalibration(cloud, plane_model)) {
            // Successful calibration - update cached results and timestamp
            last_plane_model_ = plane_model;
            last_calib_offset_ = calib_offset_;
            has_last_calibration_ = true;
            last_calibration_time_ = current_time;  // Update calibration timestamp
            LOG_EVERY_N(INFO, log_freq_calibration_)
                << "[" << sensor_name_ << "] Calibration performed successfully.";

            // If manual trigger mode and callback is set, call it with calibration results
            if (is_manual_trigger && calibration_result_callback_) {
                float roll_deg = calib_offset_.delta_roll * 180.0f / M_PI;
                float pitch_deg = calib_offset_.delta_pitch * 180.0f / M_PI;
                float height_m = calib_offset_.delta_height;
                calibration_result_callback_(sensor_name_, roll_deg, pitch_deg, height_m);
            }

            return true;
        } else {
            // Calibration failed
            if (has_last_calibration_) {
                LOG_EVERY_N(WARNING, log_freq_warning_)
                    << "[" << sensor_name_ << "] Calibration failed, using last valid calibration.";
                plane_model = last_plane_model_;
                calib_offset_ = last_calib_offset_;
                return true;
            } else {
                LOG_EVERY_N(WARNING, log_freq_warning_)
                    << "[" << sensor_name_
                    << "] Calibration failed and no valid previous calibration. Using default "
                       "ground plane (Z=0).";
                plane_model = Eigen::Vector4f(0.0f, 0.0f, 1.0f, 0.0f);
                calib_offset_ = CalibrationOffset();  // Reset to default (valid=false, 0,0,0)
                return false;
            }
        }
    }

    // Should not reach here, but return false as fallback
    return false;
}

bool RobustObstacleDetector::estimateCalibration(const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud,
                                                 Eigen::Vector4f &plane_model) {
    uint64_t start = base::getTimeInMs();
    // 4. Ground Plane Segmentation (RANSAC) with ROI for Adaptive Calibration
    // Use a stricter ROI for plane fitting to ensure stability
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_roi(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PassThrough<pcl::PointXYZ> pass_roi;
    pass_roi.setInputCloud(cloud);
    pass_roi.setFilterFieldName("x");
    pass_roi.setFilterLimits(0.5, 2.0);  // ROI: 0.5m to 2.0m ahead
    pass_roi.filter(*cloud_roi);

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_roi_z(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PassThrough<pcl::PointXYZ> pass_z;
    pass_z.setInputCloud(cloud_roi);
    pass_z.setFilterFieldName("z");
    pass_z.setFilterLimits(-0.08, 0.08);
    pass_z.filter(*cloud_roi_z);

    // If ROI has enough points, use it for RANSAC; otherwise fallback to full filtered cloud
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_for_ransac =
        (cloud_roi_z->size() > 50) ? cloud_roi_z : cloud;

    // Downsample the point cloud for calibration with 1cm voxel grid
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_downsampled_calib(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
    voxel_filter.setInputCloud(cloud_for_ransac);
    voxel_filter.setLeafSize(0.01f, 0.01f, 0.01f);  // 1cm voxel size
    voxel_filter.filter(*cloud_downsampled_calib);

    // Use downsampled cloud for RANSAC if it has enough points, otherwise use original
    if (cloud_downsampled_calib->size() < 50) {
        cloud_downsampled_calib = cloud_for_ransac;
    }

    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(0.02);  // e.g. 0.02m
    seg.setAxis(Eigen::Vector3f::UnitZ());
    seg.setEpsAngle(20.0f * M_PI / 180.0f);  // Allow 20 degrees tilt
    seg.setInputCloud(cloud_downsampled_calib);
    seg.segment(*inliers, *coefficients);

    if (inliers->indices.empty()) {
        LOG(WARNING) << "Could not estimate a planar model for the given dataset.";
        calib_offset_.is_valid = false;
        LOG(INFO) << "[" << sensor_name_
                  << "] estimateCalibration cost: " << base::getTimeInMs() - start << " ms";
        return false;
    }

    // Calculate Calibration Offsets
    // Plane equation: ax + by + cz + d = 0
    float a = coefficients->values[0];
    float b = coefficients->values[1];
    float c = coefficients->values[2];
    float d = coefficients->values[3];

    // Ensure normal points up (z component positive)
    if (c < 0) {
        a = -a;
        b = -b;
        c = -c;
        d = -d;
    }

    plane_model[0] = a;
    plane_model[1] = b;
    plane_model[2] = c;
    plane_model[3] = d;

    // Calculate offsets relative to ideal ground (0, 0, 1, 0)
    // Pitch (rotation around Y): tan(pitch) = -a/c
    calib_offset_.delta_pitch = std::atan2(-a, c);
    // Roll (rotation around X): tan(roll) = b/c
    calib_offset_.delta_roll = std::atan2(b, c);
    // Height (distance from origin to plane along Z): z = -d/c
    calib_offset_.delta_height = -d / c;

    if (std::abs(calib_offset_.delta_pitch) > 3.0 * M_PI / 180.0) {
        float pitch_deg = calib_offset_.delta_pitch * 180.0f / M_PI;
        LOG(WARNING) << "Calibration pitch angle too large: " << formatTo4SignificantDigits(pitch_deg) << " degrees";
        calib_offset_.is_valid = false;
        return false;
    }

    calib_offset_.is_valid = true;

    float roll_deg = calib_offset_.delta_roll * 180.0f / M_PI;
    float pitch_deg = calib_offset_.delta_pitch * 180.0f / M_PI;
    LOG_EVERY_N(INFO, log_freq_calibration_) << "[" << sensor_name_ << "] Calibration result: "
                          << "roll: " << formatTo4SignificantDigits(roll_deg) << " deg, "
                          << "pitch: " << formatTo4SignificantDigits(pitch_deg) << " deg, "
                          << "height: " << formatTo4SignificantDigits(calib_offset_.delta_height) << " m";

    // LOG(INFO) << "estimateCalibration cost: " << base::getTimeInMs() - start << " ms";
    return true;
}

void RobustObstacleDetector::convertAndFilterInput(const std::vector<StereoPoint> &input_points,
                                                   const Eigen::Affine3f &transform) {
    int width = 640;
    int length = 480;

    // Optimized loop: Transform + Filter + Populate internal_cloud_
    LOG_EVERY_N(INFO, log_freq_convert_) << width * length << " vs " << input_points.size();
    if (input_points.size() == width * length) {
        // internal_cloud_->reserve(input_points.size() / 2);
        // display_points_.reserve(input_points.size() / 2);
        LOG_EVERY_N(INFO, log_freq_convert_)
            << "Using optimized convertAndFilterInput for structured input.";
        for (int j = 0; j < length; ++j) {
            for (int i = 0; i < width; i += 2) {
                const auto &sp = input_points[j * width + i];
                float x = sp.point.x();
                float y = sp.point.y();
                float z = sp.point.z();

                if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
                    continue;
                }
                if (std::abs(x) < 1e-6 && std::abs(y) < 1e-6 && std::abs(z) < 1e-6) {
                    continue;
                }

                // Check raw distance
                Eigen::Vector3f pt_raw(x, y, z);
                if (pt_raw.norm() > max_dist_) continue;

                // Transform
                Eigen::Vector3f pt_levelled = transform * pt_raw;

                // Calibration cloud population
                if (pt_levelled.x() > calib_roi_x_min_ && pt_levelled.x() < calib_roi_x_max_ &&
                    pt_levelled.y() > calib_roi_y_min_ && pt_levelled.y() < calib_roi_y_max_ &&
                    pt_levelled.z() > calib_roi_z_min_ && pt_levelled.z() < calib_roi_z_max_) {
                    calibration_cloud_->push_back(
                        pcl::PointXYZ(pt_levelled.x(), pt_levelled.y(), pt_levelled.z()));
                }

                // Filter ROI
                if (pt_levelled.z() < -0.2 || pt_levelled.z() > max_height_) continue;
                if (pt_levelled.x() < 0.0 || pt_levelled.x() > max_dist_) continue;

                internal_cloud_->push_back(
                    pcl::PointXYZ(pt_levelled.x(), pt_levelled.y(), pt_levelled.z()));
                // display_points_.push_back(pt_levelled);
            }
        }
    } else {
        // internal_cloud_->reserve(input_points.size());
        // display_points_.reserve(input_points.size());
        LOG_EVERY_N(INFO, log_freq_convert_)
            << "Using general convertAndFilterInput for unstructured input.";
        for (const auto &sp : input_points) {
            float x = sp.point.x();
            float y = sp.point.y();
            float z = sp.point.z();

            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
                continue;
            }
            if (std::abs(x) < 1e-6 && std::abs(y) < 1e-6 && std::abs(z) < 1e-6) {
                continue;
            }

            Eigen::Vector3f pt_raw(x, y, z);
            if (pt_raw.norm() > max_dist_) continue;

            Eigen::Vector3f pt_levelled = transform * pt_raw;

            // Calibration cloud population
            if (pt_levelled.x() > calib_roi_x_min_ && pt_levelled.x() < calib_roi_x_max_ &&
                pt_levelled.y() > calib_roi_y_min_ && pt_levelled.y() < calib_roi_y_max_ &&
                pt_levelled.z() > calib_roi_z_min_ && pt_levelled.z() < calib_roi_z_max_) {
                calibration_cloud_->push_back(
                    pcl::PointXYZ(pt_levelled.x(), pt_levelled.y(), pt_levelled.z()));
            }

            if (pt_levelled.z() < -0.2 || pt_levelled.z() > max_height_) continue;
            if (pt_levelled.x() < 0.0 || pt_levelled.x() > max_dist_) continue;

            internal_cloud_->push_back(
                pcl::PointXYZ(pt_levelled.x(), pt_levelled.y(), pt_levelled.z()));
            // display_points_.push_back(pt_levelled);
        }
    }
}

void RobustObstacleDetector::saveDebugClouds() {
    std::string prefix = "";
    if (!debug_save_path_.empty()) {
        if (!std::filesystem::exists(debug_save_path_)) {
            std::filesystem::create_directories(debug_save_path_);
        }
        prefix = debug_save_path_;
        if (prefix.back() != '/') prefix += "/";
    }

    // NOTE: internal_cloud_ is too large and causes OOM on some devices.
    // The raw cloud is already saved by the caller as "depth_camera_origin".
    // if (!internal_cloud_->empty())
    //     pcl::io::savePLYFileBinary(prefix + "debug_1_internal.ply", *internal_cloud_);

    if (!cloud_downsampled_->empty())
        pcl::io::savePLYFileBinary(prefix + "debug_2_downsample.ply", *cloud_downsampled_);
    if (!cloud_obstacle_->empty())
        pcl::io::savePLYFileBinary(prefix + "debug_4_obstacle.ply", *cloud_obstacle_);
    if (!cloud_height_filtered_->empty())
        pcl::io::savePLYFileBinary(prefix + "debug_5_height.ply", *cloud_height_filtered_);
    if (!cloud_postprocessed_->empty())
        pcl::io::savePLYFileBinary(prefix + "debug_6_postprocess.ply", *cloud_postprocessed_);
    if (!calibration_cloud_->empty())
        pcl::io::savePLYFileBinary(prefix + "debug_calibration.ply", *calibration_cloud_);
}

}  // namespace algorithm
