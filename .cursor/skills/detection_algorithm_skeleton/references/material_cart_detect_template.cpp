#include "material_cart_detect.h"
#include <chrono>
#include <iomanip>
#include <filesystem>
#include <pcl/io/ply_io.h>

namespace perception {

// 初始化静态计数器
int MateriralCartDetect::pointcloud_save_counter_ = 0;

MateriralCartDetect::MateriralCartDetect() : BaseDetectInterface() {
    init(0);
    logAndCapture("Init MateriralCart detector.", "INFO");
}

bool MateriralCartDetect::init(uint8_t) {
    cart_detector_para_ = std::make_shared<CartDetetPara>();
    cart_detector_result_ = std::make_shared<DetectResultInfo>();
    
    // 初始化调试参数
    enable_debug_ = cart_detector_para_->enable_debug;
    enable_console_output_ = cart_detector_para_->enable_console_output;
    enable_pointcloud_save_ = cart_detector_para_->enable_pointcloud_save;
    debug_output_dir_ = cart_detector_para_->debug_output_dir;

    std_point = pcl::PointCloud<pcl::PointXYZ>::Ptr(new (pcl::PointCloud<pcl::PointXYZ>));
    clip_roi_points_first =
        pcl::PointCloud<pcl::PointXYZ>::Ptr(new (pcl::PointCloud<pcl::PointXYZ>));
    clip_roi_points_wheels =
        pcl::PointCloud<pcl::PointXYZ>::Ptr(new (pcl::PointCloud<pcl::PointXYZ>));
    clip_roi_points_cart =
        pcl::PointCloud<pcl::PointXYZ>::Ptr(new (pcl::PointCloud<pcl::PointXYZ>));
    clip_vehicle_handle =
        pcl::PointCloud<pcl::PointXYZ>::Ptr(new (pcl::PointCloud<pcl::PointXYZ>));
    clip_vehicle_chassis =
        pcl::PointCloud<pcl::PointXYZ>::Ptr(new (pcl::PointCloud<pcl::PointXYZ>));
    clip_cart_handle_left =
        pcl::PointCloud<pcl::PointXYZ>::Ptr(new (pcl::PointCloud<pcl::PointXYZ>));
    clip_cart_handle_right =
        pcl::PointCloud<pcl::PointXYZ>::Ptr(new (pcl::PointCloud<pcl::PointXYZ>));
    endpoints_cloud = pcl::PointCloud<pcl::PointXYZ>::Ptr(new (pcl::PointCloud<pcl::PointXYZ>));
    
    // 初始化MaterialCartBox结构体中的Box范围
    // 这些值可以根据实际需求进行调整
    material_cart_box_.roi_clip_filter_ = {0, 0, 0, 0, 0, 0};
    material_cart_box_.roi_wheels_filter_ = {0, 0, 0, 0, 0, 0};
    material_cart_box_.vehicle_handle = {0, 0, 0, 0, 0, 0};  // 默认值，后续可设置
    material_cart_box_.vehicle_chassis = {0, 0, 0, 0, 0, 0};  // 默认值，后续可设置
    material_cart_box_.cart_handle_right_range_ = {0, 0, 0, 0, 0, 0};  // 默认值，后续可设置
    material_cart_box_.cart_handle_left_range_ = {0, 0, 0, 0, 0, 0};   // 默认值，后续可设置
    material_cart_box_.material_cart_area = {0, 0, 0, 0, 0, 0};  // 默认值，运行时计算
    
    // 测试MaterialCartBox结构体初始化
    logAndCapture("MaterialCartBox initialized:", "INFO");
    logAndCapture("  roi_clip_filter_: " + std::to_string(material_cart_box_.roi_clip_filter_.x_min) + 
                  " " + std::to_string(material_cart_box_.roi_clip_filter_.x_max) + 
                  " " + std::to_string(material_cart_box_.roi_clip_filter_.y_min) + 
                  " " + std::to_string(material_cart_box_.roi_clip_filter_.y_max) + 
                  " " + std::to_string(material_cart_box_.roi_clip_filter_.z_min) + 
                  " " + std::to_string(material_cart_box_.roi_clip_filter_.z_max), "INFO");
    logAndCapture("  roi_wheels_filter_: " + std::to_string(material_cart_box_.roi_wheels_filter_.x_min) + 
                  " " + std::to_string(material_cart_box_.roi_wheels_filter_.x_max) + 
                  " " + std::to_string(material_cart_box_.roi_wheels_filter_.y_min) + 
                  " " + std::to_string(material_cart_box_.roi_wheels_filter_.y_max) + 
                  " " + std::to_string(material_cart_box_.roi_wheels_filter_.z_min) + 
                  " " + std::to_string(material_cart_box_.roi_wheels_filter_.z_max), "INFO");
    logAndCapture("  vehicle_handle: " + std::to_string(material_cart_box_.vehicle_handle.x_min) + 
                  " " + std::to_string(material_cart_box_.vehicle_handle.x_max) + 
                  " " + std::to_string(material_cart_box_.vehicle_handle.y_min) + 
                  " " + std::to_string(material_cart_box_.vehicle_handle.y_max) + 
                  " " + std::to_string(material_cart_box_.vehicle_handle.z_min) + 
                  " " + std::to_string(material_cart_box_.vehicle_handle.z_max), "INFO");
    logAndCapture("  vehicle_chassis: " + std::to_string(material_cart_box_.vehicle_chassis.x_min) + 
                  " " + std::to_string(material_cart_box_.vehicle_chassis.x_max) + 
                  " " + std::to_string(material_cart_box_.vehicle_chassis.y_min) + 
                  " " + std::to_string(material_cart_box_.vehicle_chassis.y_max) + 
                  " " + std::to_string(material_cart_box_.vehicle_chassis.z_min) + 
                  " " + std::to_string(material_cart_box_.vehicle_chassis.z_max), "INFO");
    logAndCapture("  cart_handle_right_range_: " + std::to_string(material_cart_box_.cart_handle_right_range_.x_min) + 
                  " " + std::to_string(material_cart_box_.cart_handle_right_range_.x_max) + 
                  " " + std::to_string(material_cart_box_.cart_handle_right_range_.y_min) + 
                  " " + std::to_string(material_cart_box_.cart_handle_right_range_.y_max) + 
                  " " + std::to_string(material_cart_box_.cart_handle_right_range_.z_min) + 
                  " " + std::to_string(material_cart_box_.cart_handle_right_range_.z_max), "INFO");
    logAndCapture("  cart_handle_left_range_: " + std::to_string(material_cart_box_.cart_handle_left_range_.x_min) + 
                  " " + std::to_string(material_cart_box_.cart_handle_left_range_.x_max) + 
                  " " + std::to_string(material_cart_box_.cart_handle_left_range_.y_min) + 
                  " " + std::to_string(material_cart_box_.cart_handle_left_range_.y_max) + 
                  " " + std::to_string(material_cart_box_.cart_handle_left_range_.z_min) + 
                  " " + std::to_string(material_cart_box_.cart_handle_left_range_.z_max), "INFO");
    logAndCapture("  material_cart_area: " + std::to_string(material_cart_box_.material_cart_area.x_min) + 
                  " " + std::to_string(material_cart_box_.material_cart_area.x_max) + 
                  " " + std::to_string(material_cart_box_.material_cart_area.y_min) + 
                  " " + std::to_string(material_cart_box_.material_cart_area.y_max) + 
                  " " + std::to_string(material_cart_box_.material_cart_area.z_min) + 
                  " " + std::to_string(material_cart_box_.material_cart_area.z_max), "INFO");
    
    // clear_points();
    return true;
}

void MateriralCartDetect::set_input_points(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr intput_points) {
    original_points = intput_points;
}



void MateriralCartDetect::process_pipline_ykk() {
    logAndCapture("==================基于YKK多料车(镂空)检测=================", "INFO");
    // ==================== 初始化阶段 ====================
    clear_points();
    
    // 重置点云保存计数器，每次算法运行都从0开始编号
    pointcloud_save_counter_ = 0;
    
    // 生成当前检测的日志文件名
    if (enable_debug_ == "true") {
        current_log_filename_ = debug_output_dir_ + "/" + generateTimestampedFilename("material_cart_detection_log") + ".txt";
        // 清空日志缓冲区，为新的检测做准备
        log_buffer_.clear();
    }
    // ==================== 点云预处理 ====================
    if (!pre_process_pointcloud()) {
        logAndCapture("点云预处理失败", "WARNING");
        setDetectionResultFailed();
        return;
    }
    // ==================== 轮子检测 ====================
    if (!extract_front_dual_wheels()) {
        logAndCapture("未检测到双轮", "WARNING");
        setDetectionResultFailed();
        return;
    }
    if (!cart_detector_result_->detected_two_piers) {
        logAndCapture("轮子聚类提取失败", "WARNING");
        setDetectionResultFailed();
            return;
        }
        
    // ==================== 把手区域计算 ====================
    // 1. 计算左右把手范围（从YAML参数读取偏移量）
    std::array<float, 6> handle_offset = {
        cart_detector_para_->handle_front_offset,   // front
        cart_detector_para_->handle_back_offset,    // back
        cart_detector_para_->handle_left_offset,    // left
        cart_detector_para_->handle_right_offset,   // right
        cart_detector_para_->handle_bottom_offset,  // bottom
        cart_detector_para_->handle_top_offset      // top
    };
    
    material_cart_box_.cart_handle_left_range_ = comput_box(
        cart_detector_result_->dual_wheels_points.first.centroid, handle_offset);
    material_cart_box_.cart_handle_right_range_ = comput_box(
        cart_detector_result_->dual_wheels_points.second.centroid, handle_offset);
    
    // 2. 计算料车区域（两个把手的最小外接框）
    material_cart_box_.material_cart_area = computeBoundingBox(
        material_cart_box_.cart_handle_left_range_, 
        material_cart_box_.cart_handle_right_range_);
    
    // ==================== 提取料车ROI区域 ====================
    roi_clip_filter_.setRoiBox(material_cart_box_.material_cart_area);
    clip_roi_points_cart = roi_clip_filter_.getROI(std_point);
    savePointCloudDebug(clip_roi_points_cart, "clip_roi_points_cart");
    
    // ==================== 点云提取 ====================
    // 3. 提取左右把手点云
    roi_clip_filter_.setRoiBox(material_cart_box_.cart_handle_left_range_);
    clip_cart_handle_left = roi_clip_filter_.getROI(std_point);
    
    roi_clip_filter_.setRoiBox(material_cart_box_.cart_handle_right_range_);
    clip_cart_handle_right = roi_clip_filter_.getROI(std_point);

    // 4. 计算车辆把手范围（使用料车区域的XY范围）
    material_cart_box_.vehicle_handle = {
        material_cart_box_.material_cart_area.x_min, 
        material_cart_box_.material_cart_area.x_max, 
        material_cart_box_.material_cart_area.y_min, 
        material_cart_box_.material_cart_area.y_max, 
        0.35, 0.7  // Z轴范围：0.35m - 0.7m
    };
    roi_clip_filter_.setRoiBox(material_cart_box_.vehicle_handle);
    clip_vehicle_handle = roi_clip_filter_.getROI(original_points);

    // 5. 计算车辆底盘范围（使用料车区域的XY范围）
    material_cart_box_.vehicle_chassis = {
        material_cart_box_.material_cart_area.x_min, 
        material_cart_box_.material_cart_area.x_max, 
        material_cart_box_.material_cart_area.y_min, 
        material_cart_box_.material_cart_area.y_max, 
        0.17, 0.3  // Z轴范围：0.17m - 0.3m
    };
    roi_clip_filter_.setRoiBox(material_cart_box_.vehicle_chassis);
    clip_vehicle_chassis = roi_clip_filter_.getROI(original_points);

    // 使用新的调试功能保存点云
    savePointCloudDebug(clip_vehicle_handle, "vehicle_handle");
    savePointCloudDebug(clip_vehicle_chassis, "vehicle_chassis");

    // ==================== 平面分析 ====================
    // 手柄模式：只提供端点，不进行方向计算
    // extractAndAnalyzePlanes(clip_vehicle_handle, "handle");
    float angle_chassis = extractAndAnalyzePlanes(clip_vehicle_chassis, "chassis");

    // ==================== 角度归一化 ====================
    // 将角度转换为指向x负方向并归一化到[-180, 0]范围
    angle_chassis = angle_chassis + 180.0;  // 旋转180度使其指向x负方向
    if (angle_chassis > 180.0) {
        angle_chassis -= 360.0;  // 如果大于180度，减去360度使其在[-180, 0]范围内
    }
    logAndCapture("归一化后的chassis角度: " + std::to_string(angle_chassis) + " 度", "INFO");

    // ==================== 边界点提取 ====================
    std::vector<Eigen::Vector3f> boundary_points;
    // 优先使用中间墩平面（若已检测到三墩），否则使用底盘平面
    // 新增参数：是否开启中间墩面计算中心点
    bool enable_middle_pier_center = cart_detector_para_->enable_middle_pier_center; // 需在参数结构体中添加该字段

    if (enable_middle_pier_center && cart_detector_result_->detected_three_piers) {
        logAndCapture("检测到中间墩，优先使用中间墩平面提取边界点", "INFO");
        boundary_points = findPlaneBoundaryPoints(cart_detector_result_->middle_pier_points.cloud);
    }
    // 兜底：若中间墩边界点不足2个，则改用底盘区域
    if (boundary_points.size() < 2) {
        logAndCapture("中间墩边界点不足2个，改用底盘区域提取边界点", "INFO");
        boundary_points = findPlaneBoundaryPoints(clip_vehicle_chassis);
    }

    Eigen::Vector3f midpoint;
    if (boundary_points.size() >= 2) {
        midpoint = (boundary_points[0] + boundary_points[1]) * 0.5f;
    } else {
        // 再次兜底：若仍无法获取边界点，使用手柄拟合中心（若可用），否则置零
        if (endpoints_cloud && endpoints_cloud->points.size() > 2) {
            midpoint = Eigen::Vector3f(
                endpoints_cloud->points[2].x,
                endpoints_cloud->points[2].y,
                endpoints_cloud->points[2].z
            );
            logAndCapture("边界点提取失败，使用手柄拟合中心作为中点", "INFO");
        } else {
            midpoint = Eigen::Vector3f::Zero();
            logAndCapture("边界点提取失败且无手柄中心可用，中点置零", "INFO");
        }
    }
    
    // ==================== 结果输出 ====================
    logAndCapture("轮子连线位姿: x=" + std::to_string(cart_detector_result_->target_pose_wheel[0]) + 
                  ", y=" + std::to_string(cart_detector_result_->target_pose_wheel[1]) +
                  ", yaw=" + std::to_string(cart_detector_result_->target_pose_wheel[2] / M_PI * 180.0) + "°", "INFO");
    // logAndCapture("手柄拟合位姿: x=" + std::to_string(endpoints_cloud->points[2].x) + 
    //               ", y=" + std::to_string(endpoints_cloud->points[2].y) +
    //               ", yaw=" + std::to_string(angle_chassis) + "°", "INFO");
    logAndCapture("平面端点位姿: x=" + std::to_string(midpoint.x()) + 
                  ", y=" + std::to_string(midpoint.y()) +
                  ", yaw=" + std::to_string(angle_chassis) + "°", "INFO");
    
    // 设置最终检测结果
    setDetectionResultSuccess(midpoint.x(), midpoint.y(), angle_chassis * M_PI / 180.0);
    logAndCapture("==================检测完成==================", "INFO");
    
    // 保存检测日志
    if (enable_debug_ == "true") {
        saveDetectionLogs(cart_detector_result_);
    }
}

DetectResultInfoPtr MateriralCartDetect::get_result() { return cart_detector_result_; }

void MateriralCartDetect::detect(void *input_target, DetectResult &output_infos,
                                 const DetectionParams &input_param) {
    auto point_cloud = static_cast<PointCloudPtr *>(input_target);
    PointCloudPtr origin_cloud(new PointCloud);
    copyPointCloud(*point_cloud, origin_cloud);
    pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_origin_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    perception::convertLocalPointCloudToPointCloud(origin_cloud, pcl_origin_cloud);
    //业务层传参方式避免改算法内部
    // cart_detector_para_->maxDistance = input_param.material_detector_params.wheel_distance_max;
    // cart_detector_para_->minDistance = input_param.material_detector_params.wheel_distance_min;
    std::string config_file_path;
    // config_file_path = "/home/std/workspace/standard_perception/src/detectors/material_cart_detection/config/material_cart_detect_params.yaml";
    config_file_path = "/sros/cfg/material_cart_detect_params.yaml";
    loadParametersFromYaml(config_file_path);
    set_input_points(pcl_origin_cloud);
    process_pipline_ykk();
    output_infos = output_std_infos;
}

DetResults MateriralCartDetect::detect(const StandardData &data, const DetectionParams &params) {
    return DetResults();
}

MateriralCartDetect::~MateriralCartDetect() {}

void MateriralCartDetect::clear_points() {
    // intersection_point.clear();
    // original_points->points.clear();
    clip_roi_points_first->points.clear();
    std_point->points.clear();
    clip_roi_points_wheels->points.clear();
    clip_roi_points_cart->points.clear();
    clip_vehicle_handle->points.clear();
    clip_vehicle_chassis->points.clear();
    clip_cart_handle_left->points.clear();
    clip_cart_handle_right->points.clear();

    // 重置检测输出（每次 detect 都需清空上次的结果）
    cart_detector_result_->target_pose << 0, 0, 0;
    cart_detector_result_->target_pose_wheel << 0, 0, 0;
    cart_detector_result_->detected_two_piers = false;
    cart_detector_result_->detected_three_piers = false;

    // 清空（或重建）点云结果容器
    if (cart_detector_result_->bottom_rail_points) {
        cart_detector_result_->bottom_rail_points->clear();
    } else {
        cart_detector_result_->bottom_rail_points.reset(new pcl::PointCloud<pcl::PointXYZ>);
    }

    if (cart_detector_result_->vertical_edges_points.first) {
        cart_detector_result_->vertical_edges_points.first->clear();
    } else {
        cart_detector_result_->vertical_edges_points.first.reset(new pcl::PointCloud<pcl::PointXYZ>);
    }
    if (cart_detector_result_->vertical_edges_points.second) {
        cart_detector_result_->vertical_edges_points.second->clear();
    } else {
        cart_detector_result_->vertical_edges_points.second.reset(new pcl::PointCloud<pcl::PointXYZ>);
    }

    // 重置双轮聚类结果
    cart_detector_result_->dual_wheels_points.first = {
        pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>),
        Eigen::Vector4f(0, 0, 0, 0)
    };
    cart_detector_result_->dual_wheels_points.second = {
        pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>),
        Eigen::Vector4f(0, 0, 0, 0)
    };

    // 重置中间墩结果
    cart_detector_result_->middle_pier_points = {
        pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>),
        Eigen::Vector4f(0, 0, 0, 0)
    };

    if (cart_detector_result_->left_endpoints) {
        cart_detector_result_->left_endpoints->clear();
    } else {
        cart_detector_result_->left_endpoints.reset(new pcl::PointCloud<pcl::PointXYZ>);
    }
    if (cart_detector_result_->right_endpoints) {
        cart_detector_result_->right_endpoints->clear();
    } else {
        cart_detector_result_->right_endpoints.reset(new pcl::PointCloud<pcl::PointXYZ>);
    }

    // 本地缓存与计数器复位
    two_wheels_dis = 0.0;
    endpoints_cloud->points.clear();

    
}

bool MateriralCartDetect::pre_process_pointcloud() {
    if (original_points->points.empty()) {
        logAndCapture("输入原始点云无数据！", "INFO");
        return false;
    }
    logAndCapture("original_points size: " + std::to_string(original_points->points.size()), "INFO");
    // 重新赋值roi_clip_filter_（从YAML参数读取）
    material_cart_box_.roi_clip_filter_ = {
        cart_detector_para_->roi_clip_x_min, cart_detector_para_->roi_clip_x_max,
        cart_detector_para_->roi_clip_y_min, cart_detector_para_->roi_clip_y_max,
        cart_detector_para_->roi_clip_z_min, cart_detector_para_->roi_clip_z_max
    };
    logAndCapture("ROI裁剪区域参数: " + std::to_string(material_cart_box_.roi_clip_filter_.x_min) + 
                  " " + std::to_string(material_cart_box_.roi_clip_filter_.x_max) + 
                  " " + std::to_string(material_cart_box_.roi_clip_filter_.y_min) + 
                  " " + std::to_string(material_cart_box_.roi_clip_filter_.y_max) + 
                  " " + std::to_string(material_cart_box_.roi_clip_filter_.z_min) + 
                  " " + std::to_string(material_cart_box_.roi_clip_filter_.z_max), "INFO");


    roi_clip_filter_.setRoiBox(material_cart_box_.roi_clip_filter_);
    clip_roi_points_first = roi_clip_filter_.getROI(original_points);

    transformed_to_stdpoints();
    savePointCloudDebug(original_points, "original_points");
    savePointCloudDebug(std_point, "std_point");
    return true;
}

void MateriralCartDetect::transformed_to_stdpoints() {
    Eigen::Affine3f transform = Eigen::Affine3f::Identity();
    const double pitch_angle_deg = DEG2RAD(cart_detector_para_->install_pitch);
    const double z_offset = cart_detector_para_->install_z;
    transform.rotate(Eigen::AngleAxisf(pitch_angle_deg, Eigen::Vector3f::UnitY()));
    transform.translation() << 0, 0, z_offset;
    pcl::transformPointCloud(*clip_roi_points_first, *std_point, transform);
}

bool MateriralCartDetect::extract_front_dual_wheels() {
    // 重新赋值roi_wheels_filter_（从YAML参数读取）
    material_cart_box_.roi_wheels_filter_ = {
        cart_detector_para_->roi_wheels_x_min, cart_detector_para_->roi_wheels_x_max,
        cart_detector_para_->roi_wheels_y_min, cart_detector_para_->roi_wheels_y_max,
        cart_detector_para_->roi_wheels_z_min, cart_detector_para_->roi_wheels_z_max
    };  //基于斯坦德坐标系的roi
    logAndCapture("轮子检测区域参数: " + std::to_string(material_cart_box_.roi_wheels_filter_.x_min) + 
                  " " + std::to_string(material_cart_box_.roi_wheels_filter_.x_max) + 
                  " " + std::to_string(material_cart_box_.roi_wheels_filter_.y_min) + 
                  " " + std::to_string(material_cart_box_.roi_wheels_filter_.y_max) + 
                  " " + std::to_string(material_cart_box_.roi_wheels_filter_.z_min) + 
                  " " + std::to_string(material_cart_box_.roi_wheels_filter_.z_max), "INFO");
    roi_clip_filter_.setRoiBox(material_cart_box_.roi_wheels_filter_);
    clip_roi_points_wheels = roi_clip_filter_.getROI(std_point);
    cart_detector_result_->dual_wheels_points = clusterWithDistanceCheck();
    if (!cart_detector_result_->dual_wheels_points.first.cloud->empty()) {
        logAndCapture("step1: dual wheels is extrctsd sucessfully! ", "INFO");
        return true;
    }
    return false;
}








std::pair<ClusterResult, ClusterResult> MateriralCartDetect::clusterWithDistanceCheck() {
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_points(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::RadiusOutlierRemoval<pcl::PointXYZ> radius_filter;
    radius_filter.setInputCloud(clip_roi_points_wheels);
    radius_filter.setRadiusSearch(cart_detector_para_->filter_radius);
    radius_filter.setMinNeighborsInRadius(cart_detector_para_->filter_min_neighbors);
    radius_filter.filter(*filtered_points);
    savePointCloudDebug(clip_roi_points_wheels, "clip_roi_points_wheels");
    savePointCloudDebug(filtered_points, "wheel_filter_radius");

    logAndCapture("After radius filtering: " + std::to_string(filtered_points->points.size()) + " points remain.", "INFO");

    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(filtered_points);
    std::vector<pcl::PointIndices> cluster_indices;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(cart_detector_para_->clusterTolerance);
    ec.setMinClusterSize(cart_detector_para_->minClusterSize);
    ec.setMaxClusterSize(cart_detector_para_->maxClusterSize);
    ec.setSearchMethod(tree);
    ec.setInputCloud(filtered_points);
    ec.extract(cluster_indices);

    std::vector<ClusterResult> clusters;
    // 收集中间墩候选聚类（满足 middle_pier_max_x_extent 与 middle_pier_max_y_extent 的 XY 尺寸约束）
    std::vector<ClusterResult> middle_pier_candidate;
    std::vector<std::pair<ClusterResult, ClusterResult>> valid_pairs;
    cart_detector_result_->detected_two_piers = false;
    two_wheels_dis = 0;
    for (const auto &it : cluster_indices) {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_cluster(new pcl::PointCloud<pcl::PointXYZ>);
        for (const auto &idx : it.indices) {
            cloud_cluster->points.push_back((*filtered_points)[idx]);
        }
        cloud_cluster->width = cloud_cluster->points.size();
        cloud_cluster->height = 1;
        cloud_cluster->is_dense = true;

        // 计算该聚类的XY外接框尺寸，用于判定是否可能为轮子
        float min_x = std::numeric_limits<float>::max();
        float max_x = std::numeric_limits<float>::lowest();
        float min_y = std::numeric_limits<float>::max();
        float max_y = std::numeric_limits<float>::lowest();
        for (const auto &p : cloud_cluster->points) {
            if (p.x < min_x) min_x = p.x;
            if (p.x > max_x) max_x = p.x;
            if (p.y < min_y) min_y = p.y;
            if (p.y > max_y) max_y = p.y;
        }
        float extent_x = max_x - min_x;
        float extent_y = max_y - min_y;

        // 先计算质心，便于后续候选/聚类使用
        Eigen::Vector4f centroid;
        pcl::compute3DCentroid(*cloud_cluster, centroid);

        // 中间墩候选筛选：聚类在 XY 平面上的尺寸需落在 [min, max] 区间
        if (extent_x >= cart_detector_para_->middle_pier_min_x_extent &&
            extent_x <= cart_detector_para_->middle_pier_max_x_extent &&
            extent_y >= cart_detector_para_->middle_pier_min_y_extent &&
            extent_y <= cart_detector_para_->middle_pier_max_y_extent) {
            // 放在轮子尺寸过滤之前，避免被 continue 跳过
            middle_pier_candidate.push_back({cloud_cluster, centroid});
        }

        // 如果XY任一方向尺寸超过阈值（默认0.20m），认为不是轮子，跳过
        if (extent_x > cart_detector_para_->wheel_max_xy_extent ||
            extent_y > cart_detector_para_->wheel_max_xy_extent) {
            logAndCapture(
                "cluster rejected by XY extent: extent_x=" + std::to_string(extent_x) +
                ", extent_y=" + std::to_string(extent_y) +
                ", limit=" + std::to_string(cart_detector_para_->wheel_max_xy_extent),
                "INFO");
            continue;
        }

        // 查找 cloud_cluster 中 z 最大值
        float max_z = std::numeric_limits<float>::lowest();
        for (const auto &point : cloud_cluster->points) {
            if (point.z > max_z) {
                max_z = point.z;
            }
        }
        // 如果 z 最大值小于最小Z阈值（可配置），跳过该聚类
        if (max_z < cart_detector_para_->wheel_cluster_min_peak_z) {
            continue;
        }

        clusters.push_back({cloud_cluster, centroid});
    }
    logAndCapture("clusters all.size: " + std::to_string(cluster_indices.size()), "INFO");
    logAndCapture("clusters candidate size: " + std::to_string(clusters.size()), "INFO");
    logAndCapture("middle_pier_candidate size: " + std::to_string(middle_pier_candidate.size()), "INFO");

    if (clusters.size() < 2) {
        logAndCapture("clusters is empty! can't find wheels!", "INFO");
        return {
            ClusterResult{pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>),
                          Eigen::Vector4f()},
            ClusterResult{pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>),
                          Eigen::Vector4f()}};
    } else {
        for (size_t i = 0; i < clusters.size(); i++) {
            savePointCloudDebug(clusters[i].cloud, "cluster" + std::to_string(i));
        }

        Eigen::Vector3f left_mean_point, right_mean_point;

        for (size_t i = 0; i < clusters.size(); ++i) {
            for (size_t j = i + 1; j < clusters.size(); ++j) {
                Eigen::Vector3f point1 = clusters[i].centroid.head<3>();
                Eigen::Vector3f point2 = clusters[j].centroid.head<3>();
                if (point1[1] * point2[1] < 0) {
                    left_mean_point = (point1[1] > 0) ? point1 : point2;
                    right_mean_point = (point1[1] < 0) ? point1 : point2;

                    logAndCapture("clusters centroid left: " + std::to_string(left_mean_point(0)) + " " + 
                                  std::to_string(left_mean_point(1)) + " " + std::to_string(left_mean_point(2)), "INFO");
                    logAndCapture("clusters centroid right: " + std::to_string(right_mean_point(0)) + " " + 
                                  std::to_string(right_mean_point(1)) + " " + std::to_string(right_mean_point(2)), "INFO");

                    two_wheels_dis = (left_mean_point - right_mean_point).norm();
                    Eigen::Vector3f direction_wheel = right_mean_point - left_mean_point;

                    float angle_degree =
                        acos(direction_wheel.dot(Eigen::Vector3f(0, 1, 0))) * 180.0 / M_PI;

                    logAndCapture("two_wheels_dis: " + std::to_string(two_wheels_dis), "INFO");
                    Eigen::Vector3f center = (left_mean_point + right_mean_point) / 2.0;
                    Eigen::Vector3f norm_wheel =
                        Eigen::Vector3f(0, 0, 1).cross(direction_wheel).normalized();
                    Eigen::Vector3f norm_final_wheel =
                        (norm_wheel[0] > 0) ? norm_wheel : -norm_wheel;
                    float angle_wheel = atan2(-norm_final_wheel[1], -norm_final_wheel[0]);
                    float angle_wheel_angle = angle_wheel / M_PI * 180.0;
                    logAndCapture("cluster line: x:" + std::to_string(center[0]) + " y:" + std::to_string(center[1]) +
                                  " yaw():" + std::to_string(angle_wheel_angle) + " degree", "INFO");
                    // 正向语义：角度在(±180°±tolerance)范围内且不等于±180°
                    const float tol = cart_detector_para_->wheel_orientation_tolerance_deg;
                    bool is_orientation_valid =
                        (std::fabs(180.0f - std::fabs(angle_wheel_angle)) < tol) &&
                        (std::fabs(angle_wheel_angle) < 180.0f);
                    if (!is_orientation_valid) {
                        logAndCapture("wheels angle is err!", "INFO");
                    }

                    if (two_wheels_dis >= cart_detector_para_->minDistance &&
                        two_wheels_dis <= cart_detector_para_->maxDistance && is_orientation_valid) {
                        cart_detector_result_->detected_two_piers = true;
                        logAndCapture("Detected wheel centers at: " + std::to_string(center(0)) + " " + 
                                      std::to_string(center(1)) + " " + std::to_string(center(2)), "INFO");
                        if (clusters[i].centroid[1] * clusters[j].centroid[1] < 0) {
                            if (clusters[i].centroid[1] > 0 && clusters[j].centroid[1] < 0) {
                                valid_pairs.emplace_back(clusters[i], clusters[j]);
                            }
                            valid_pairs.emplace_back(clusters[j], clusters[i]);
                        }
                    } else {
                        logAndCapture("wheels two_wheels_dis is err!", "INFO");
                    }
                } else {
                    logAndCapture("cluster not on both sides!", "INFO");
                }
            }
        }
        // 在所有满足条件的点对中选择距离最短的作为最终结果
        if (!valid_pairs.empty()) {
            auto min_pair =
                std::min_element(valid_pairs.begin(), valid_pairs.end(),
                                 [](const std::pair<ClusterResult, ClusterResult> &a,
                                    const std::pair<ClusterResult, ClusterResult> &b) {
                                     Eigen::Vector3f diff_a =
                                         a.first.centroid.head<3>() - a.second.centroid.head<3>();
                                     Eigen::Vector3f diff_b =
                                         b.first.centroid.head<3>() - b.second.centroid.head<3>();
                                     return diff_a.norm() < diff_b.norm();
                                 });
            two_wheels_dis =
                (min_pair->first.centroid.head<3>() - min_pair->second.centroid.head<3>()).norm();
            cart_detector_result_->detected_two_piers = true;
            logAndCapture("Closest wheel pair distance: " + std::to_string(two_wheels_dis), "INFO");

            wheel_cluster_points[0] =min_pair->first.centroid.head<3>();   //left
            wheel_cluster_points[1] =min_pair->second.centroid.head<3>();   //right
            Eigen::Vector3f center = (wheel_cluster_points[1] + wheel_cluster_points[0]) / 2.0;
            Eigen::Vector3f direction_wheel = wheel_cluster_points[1] - wheel_cluster_points[0];
            Eigen::Vector3f norm_wheel = Eigen::Vector3f(0, 0, 1).cross(direction_wheel);
            norm_wheel = norm_wheel.normalized();
            Eigen::Vector3f norm_final_wheel =
                norm_wheel[0] > 0 ? norm_wheel : Eigen::Vector3f(-norm_wheel);
            auto angle_wheel = atan2(-norm_final_wheel[1], -norm_final_wheel[0]);
            cart_detector_result_->target_pose_wheel = {center[0], center[1], angle_wheel};
            // 检测到有效的左右两轮（两墩）
            cart_detector_result_->detected_two_piers = true;
            logAndCapture("校验后：轮子对接中心点:" + std::to_string(cart_detector_result_->target_pose_wheel(0)) + " " + 
                          std::to_string(cart_detector_result_->target_pose_wheel(1)) + " " + 
                          std::to_string(cart_detector_result_->target_pose_wheel(2)), "INFO");
            // 对候选中间墩进行等距半距判定
            if (!middle_pier_candidate.empty()) {
                Eigen::Vector3f left_c = min_pair->first.centroid.head<3>();
                Eigen::Vector3f right_c = min_pair->second.centroid.head<3>();
                float half = two_wheels_dis * 0.5f;
                float tol = std::fabs(half * cart_detector_para_->middle_pier_half_distance_tolerance_ratio);

                int best_idx = -1;
                float best_err = std::numeric_limits<float>::max();
                for (size_t k = 0; k < middle_pier_candidate.size(); ++k) {
                    const auto &cand = middle_pier_candidate[k];
                    Eigen::Vector3f c = cand.centroid.head<3>();
                    float dl = (c - left_c).norm();
                    float dr = (c - right_c).norm();
                    float err_half = std::fabs(dl - half) + std::fabs(dr - half);
                    logAndCapture("err_half= " + std::to_string(err_half));
                    // 需同时接近 half，且两侧基本等距
                    if (std::fabs(dl - half) <= tol && std::fabs(dr - half) <= tol) {
                        if (err_half < best_err) {
                            best_err = err_half;
                            best_idx = static_cast<int>(k);
                        }
                    }
                    logAndCapture("best_idx= " + std::to_string(best_idx));
                }
                logAndCapture("half= " + std::to_string(half) +
                                  ", tol= " + std::to_string(tol) +
                                  ", err= " + std::to_string(best_err), "INFO");
                if (best_idx >= 0) {
                    const auto &best = middle_pier_candidate[best_idx];
                    // 输出并保存最佳候选
                    logAndCapture("校验后：三墩提取成功！");
                    savePointCloudDebug(best.cloud, "middle_pier_best_candidate");
                    // 适配对外结果：写入 middle_pier_points
                    cart_detector_result_->middle_pier_points = best;
                    cart_detector_result_->detected_three_piers = true;
                } else {
                    logAndCapture("No middle pier candidate meets half-distance equidistance check.", "INFO");
                    // 未命中则清空 middle_pier_points
                    cart_detector_result_->middle_pier_points = {
                        pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>),
                        Eigen::Vector4f()
                    };
                    cart_detector_result_->detected_three_piers = false;
                }
            }

            return *min_pair;
        }
        // 没有找到满足条件的点对
        logAndCapture("No valid wheel clusters found!", "INFO");
        return {
            ClusterResult{pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>),
                          Eigen::Vector4f()},
            ClusterResult{pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>),
                          Eigen::Vector4f()}};
    }
}


Box MateriralCartDetect::comput_box(const Eigen::Vector4f& center_point, const std::array<float, 6>& offsets) {
    // offsets array format: [front, back, left, right, bottom, top]
    double cart_box_x_min = center_point[0] - offsets[1];  // back offset
    double cart_box_x_max = center_point[0] + offsets[0];  // front offset
    double cart_box_y_min = center_point[1] - offsets[2];  // left offset
    double cart_box_y_max = center_point[1] + offsets[3];  // right offset 
    double cart_box_z_min = center_point[2]- offsets[4];  // bottom offset
    double cart_box_z_max = center_point[2] + offsets[5];  // top offset
    
    Box roi_range = {cart_box_x_min, cart_box_x_max, cart_box_y_min,
                    cart_box_y_max, cart_box_z_min, cart_box_z_max};
    logAndCapture("Computed ROI range from center point: " + std::to_string(roi_range.x_min) + " " + 
                  std::to_string(roi_range.x_max) + " " + std::to_string(roi_range.y_min) + " " + 
                  std::to_string(roi_range.y_max) + " " + std::to_string(roi_range.z_min) + " " + 
                  std::to_string(roi_range.z_max), "INFO");
    return roi_range;
}








float MateriralCartDetect::extractAndAnalyzePlanes(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, const std::string& name) {
    // 检查输入点云是否为空
    if (cloud->empty()) {
        throw std::runtime_error("输入点云为空！");
    }

    // 步骤1：提取平面
    std::vector<Plane> planes;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_remaining(new pcl::PointCloud<pcl::PointXYZ>(*cloud));
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(cart_detector_para_->plane_distance_threshold); // 距离阈值
    seg.setMaxIterations(1000);
    seg.setInputCloud(cloud_remaining);

    int plane_count = 0;
    while (planes.size() < 3 && cloud_remaining->size() > 50) { // 最多提取3个平面
        pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
        pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
        seg.segment(*inliers, *coefficients);

        if (inliers->indices.size() < 50) break;

        // 提取平面点云
        pcl::PointCloud<pcl::PointXYZ>::Ptr plane_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::ExtractIndices<pcl::PointXYZ> extract;
        extract.setInputCloud(cloud_remaining);
        extract.setIndices(inliers);
        extract.filter(*plane_cloud);

        // 保存每个平面的点云
        savePointCloudDebug(plane_cloud, "plane_" + name + "_" + std::to_string(plane_count));
        plane_count++;

        // 存储平面信息
        Plane plane;
        plane.cloud = plane_cloud;
        plane.normal = Eigen::Vector3f(coefficients->values[0], coefficients->values[1], coefficients->values[2]);
        plane.d = coefficients->values[3];
        planes.push_back(plane);

        // 移除已提取的平面点
        extract.setNegative(true);
        extract.filter(*cloud_remaining);
    }


    // 步骤2：筛选平面（选择点数最多的平面作为最可靠平面）
    if (planes.empty()) {
        throw std::runtime_error("未找到有效平面！");
    }

    Plane best_plane = planes[0];
    for (const auto& plane : planes) {
        if (plane.cloud->size() > best_plane.cloud->size()) {
            best_plane = plane;
        }
    }

    // 保存最可靠平面的点云
    savePointCloudDebug(best_plane.cloud, "best_plane_" + name);

    // 如果是手柄平面，提取直线
    if (name == "handle") {
        // 将点云按y坐标分割为两部分
        pcl::PointCloud<pcl::PointXYZ>::Ptr left_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::PointCloud<pcl::PointXYZ>::Ptr right_cloud(new pcl::PointCloud<pcl::PointXYZ>);

        left_cloud = clip_cart_handle_left;
        right_cloud = clip_cart_handle_right;

        // 保存分割后的点云
        savePointCloudDebug(left_cloud, "handle_left_cloud");
        savePointCloudDebug(right_cloud, "handle_right_cloud");

        // 分别对两部分点云拟合直线
        auto fitLine = [this](pcl::PointCloud<pcl::PointXYZ>::Ptr input_cloud, const std::string& side) {
            if (input_cloud->points.size() < 10) {
                logAndCapture(side + "侧点云数量不足，无法拟合直线", "INFO");
                return;
            }

            pcl::PointIndices::Ptr line_inliers(new pcl::PointIndices);
            pcl::ModelCoefficients::Ptr line_coefficients(new pcl::ModelCoefficients);
            pcl::SACSegmentation<pcl::PointXYZ> line_seg;
            line_seg.setOptimizeCoefficients(true);
            line_seg.setModelType(pcl::SACMODEL_LINE);
            line_seg.setMethodType(pcl::SAC_RANSAC);
            line_seg.setDistanceThreshold(0.01);
            line_seg.setMaxIterations(1000);
            line_seg.setInputCloud(input_cloud);
            line_seg.segment(*line_inliers, *line_coefficients);

            if (line_inliers->indices.size() > 0) {
                // 提取直线点云
                pcl::PointCloud<pcl::PointXYZ>::Ptr line_cloud(new pcl::PointCloud<pcl::PointXYZ>);
                pcl::ExtractIndices<pcl::PointXYZ> extract;
                extract.setInputCloud(input_cloud);
                extract.setIndices(line_inliers);
                extract.filter(*line_cloud);

                // 保存直线点云
                savePointCloudDebug(line_cloud, "line_" + side);

                // 计算直线方向向量
                Eigen::Vector3f line_direction(line_coefficients->values[3], 
                                             line_coefficients->values[4], 
                                             line_coefficients->values[5]);
                line_direction.normalize();

                // 计算直线角度
                float line_angle = atan2(line_direction(1), line_direction(0)) * 180.0 / M_PI;
                logAndCapture(side + "侧直线方向向量: (" + std::to_string(line_direction(0)) + ", " + 
                         std::to_string(line_direction(1)) + ", " + std::to_string(line_direction(2)) + ")", "INFO");
                logAndCapture(side + "侧直线角度: " + std::to_string(line_angle) + " 度", "INFO");
            } else {
                logAndCapture(side + "侧未能提取到直线", "INFO");
            }
        };

        // 对左右两部分点云分别拟合直线
        fitLine(left_cloud, "left");
        fitLine(right_cloud, "right");

        if (!left_cloud->empty() && !right_cloud->empty()) {
            // 计算左直线点云的中心点
            Eigen::Vector4f left_centroid;
            pcl::compute3DCentroid(*left_cloud, left_centroid);
            
            // 计算右直线点云的中心点
            Eigen::Vector4f right_centroid;
            pcl::compute3DCentroid(*right_cloud, right_centroid);
            
            // 提取XY坐标并计算平均中心点
            Eigen::Vector4f center_point;
            center_point(0) = (left_centroid(0) + right_centroid(0)) / 2.0;  // X坐标平均
            center_point(1) = (left_centroid(1) + right_centroid(1)) / 2.0;  // Y坐标平均
            center_point(2) = 0.0;  // Z坐标设为0（XOY平面）
            center_point(3) = 1.0;
            
            // 输出计算结果
            logAndCapture("左直线中心点: (" + std::to_string(left_centroid(0)) + ", " + 
                    std::to_string(left_centroid(1)) + ", " + std::to_string(left_centroid(2)) + ")", "INFO");
            logAndCapture("右直线中心点: (" + std::to_string(right_centroid(0)) + ", " + 
                    std::to_string(right_centroid(1)) + ", " + std::to_string(right_centroid(2)) + ")", "INFO");
            logAndCapture("两条直线的中心点xxxx: (" + std::to_string(center_point(0)) + ", " + 
                    std::to_string(center_point(1)) + ", " + std::to_string(center_point(2)) + ")", "INFO");
            
            // 清空并更新intersection_point成员变量
            intersection_point.clear();
            
            // 添加左右两个端点到intersection_point
            const float height = 0.5;
            Eigen::Vector3f left_point(left_centroid(0), left_centroid(1), height);
            Eigen::Vector3f right_point(right_centroid(0), right_centroid(1), height);
            intersection_point.push_back(left_point);
            intersection_point.push_back(right_point);
            
            // 调用封装函数生成三个点的点云
            createThreePointsCloud(intersection_point, endpoints_cloud);
            
            // 保存中心点集合
            savePointCloudDebug(endpoints_cloud, "handle_endpoints_and_center");
        } else {
            logAndCapture("左右点云不完整，无法计算中心点", "INFO");
            // 确保空数据时清空向量
            intersection_point.clear();
        }

    }

    // 步骤3：使用平面法向量计算纵向方向角度
    // 由于平面法向量垂直于平面，我们需要将其旋转90度来获得纵向方向
    Eigen::Vector3f normal = best_plane.normal;
    // 确保法向量指向正确的方向（如果需要的话）
    if (normal(0) < 0) {
        normal = -normal;
    }

    // 计算纵向方向角度（在xy平面上的投影）
    float v_x = normal(0);
    float v_y = normal(1);
    float theta_rad = std::atan2(v_y, v_x);
    float theta_deg = theta_rad * 180.0 / M_PI;

    // 输出调试信息
    logAndCapture("最可靠平面点数: " + std::to_string(best_plane.cloud->size()), "INFO");
    logAndCapture("平面法向量: (" + std::to_string(best_plane.normal(0)) + ", " + 
              std::to_string(best_plane.normal(1)) + ", " + std::to_string(best_plane.normal(2)) + ")", "INFO");
    logAndCapture("name: " + name + "纵向方向角度: " + std::to_string(theta_deg) + " 度", "INFO");

    return theta_deg;
}

std::vector<Eigen::Vector3f> MateriralCartDetect::findPlaneBoundaryPoints(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud) {
    // 清空历史缓存，结果只在成功提取左右端点时写入
    plane_end_points.clear();
    if (cloud->points.size() < 10) {
        logAndCapture("点云数量不足，无法提取边界点", "INFO");
        return {};
    }

    // 1. 平面提取
    pcl::PointCloud<pcl::PointXYZ>::Ptr plane_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    
    pcl::SACSegmentation<pcl::PointXYZ> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setDistanceThreshold(cart_detector_para_->boundary_plane_distance_threshold);
    seg.setInputCloud(cloud);
    seg.segment(*inliers, *coefficients);

    if (inliers->indices.size() == 0) {
        logAndCapture("Could not estimate a planar model for the given dataset.", "ERROR");
        return {};
    }

    // 提取平面点云
    pcl::ExtractIndices<pcl::PointXYZ> extract;
    extract.setInputCloud(cloud);
    extract.setIndices(inliers);
    extract.setNegative(false);
    extract.filter(*plane_cloud);

    // 保存提取的平面点云
    savePointCloudDebug(plane_cloud, "extracted_plane");

    // 2. 边界提取
    // 计算法向量
    pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
    pcl::PointCloud<pcl::Normal>::Ptr cloud_normals(new pcl::PointCloud<pcl::Normal>);
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());
    ne.setInputCloud(plane_cloud);
    ne.setSearchMethod(tree);
    ne.setKSearch(10);
    ne.compute(*cloud_normals);

    // 提取边界点
    pcl::BoundaryEstimation<pcl::PointXYZ, pcl::Normal, pcl::Boundary> be;
    pcl::PointCloud<pcl::Boundary>::Ptr cloud_boundaries(new pcl::PointCloud<pcl::Boundary>);
    be.setInputCloud(plane_cloud);
    be.setInputNormals(cloud_normals);
    be.setSearchMethod(tree);
    be.setAngleThreshold(M_PI / 2);
    be.setKSearch(10);
    be.compute(*cloud_boundaries);

    // 提取边界点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr boundary_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    for (size_t i = 0; i < plane_cloud->points.size(); ++i) {
        if (cloud_boundaries->points[i].boundary_point > 0) {
            boundary_cloud->points.push_back(plane_cloud->points[i]);
        }
    }
    boundary_cloud->width = boundary_cloud->points.size();
    boundary_cloud->height = 1;

    // 保存边界点云
    savePointCloudDebug(boundary_cloud, "boundary_points");

    // 按y坐标排序
    std::sort(boundary_cloud->points.begin(), boundary_cloud->points.end(),
              [](const pcl::PointXYZ &a, const pcl::PointXYZ &b) { return a.y < b.y; });

    // 提取左右端点
    pcl::PointCloud<pcl::PointXYZ>::Ptr left_endpoints(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr right_endpoints(new pcl::PointCloud<pcl::PointXYZ>);

    // 取前20个点作为左端点
    for (size_t i = 0; i < std::min(size_t(10), boundary_cloud->points.size()); ++i) {
        left_endpoints->points.push_back(boundary_cloud->points[i]);
    }
    left_endpoints->width = left_endpoints->points.size();
    left_endpoints->height = 1;

    // 取后20个点作为右端点
    for (size_t i = std::max(size_t(0), boundary_cloud->points.size() - 10); i < boundary_cloud->points.size(); ++i) {
        right_endpoints->points.push_back(boundary_cloud->points[i]);
    }
    right_endpoints->width = right_endpoints->points.size();
    right_endpoints->height = 1;

    // 保存左右端点云到检测结果中
    cart_detector_result_->left_endpoints = left_endpoints;
    cart_detector_result_->right_endpoints = right_endpoints;
    
    // 同时保存到文件用于调试
    savePointCloudDebug(left_endpoints, "left_endpoints");
    savePointCloudDebug(right_endpoints, "right_endpoints");

    // 计算左右端点的平均值
    Eigen::Vector3f left_sum(0, 0, 0);
    Eigen::Vector3f right_sum(0, 0, 0);
    for (const auto &point : left_endpoints->points) {
        left_sum += point.getVector3fMap();
    }
    for (const auto &point : right_endpoints->points) {
        right_sum += point.getVector3fMap();
    }

    bool has_left = !left_endpoints->points.empty();
    bool has_right = !right_endpoints->points.empty();
    if (has_left && has_right) {
        Eigen::Vector3f left_avg = left_sum / static_cast<float>(left_endpoints->points.size());
        Eigen::Vector3f right_avg = right_sum / static_cast<float>(right_endpoints->points.size());
        left_avg[2] = 0.18f;
        right_avg[2] = 0.18f;
        plane_end_points = {left_avg, right_avg};

        // 计算中点并记录
        Eigen::Vector3f midpoint = (left_avg + right_avg) * 0.5f;
        logAndCapture("Boundary midpoint: x:" + std::to_string(midpoint.x()) + " y:" + std::to_string(midpoint.y()) + " z:" + std::to_string(midpoint.z()), "INFO");
        return plane_end_points;
    } else {
        logAndCapture("左右端点不足，无法构成平面边界点", "INFO");
        return {};
    }
}

void MateriralCartDetect::createThreePointsCloud(const std::vector<Eigen::Vector3f>& intersection_point,
                                                pcl::PointCloud<pcl::PointXYZ>::Ptr endpoints_cloud) {
    // 清空输出点云
    endpoints_cloud->clear();
    
    // 检查输入参数有效性
    if (intersection_point.size() < 2) {
        logAndCapture("intersection_point size is less than 2, cannot create three points cloud", "WARNING");
        return;
    }
    
    // 计算中心点（左右两个端点的中点）
    Eigen::Vector3f center_point = (intersection_point[0] + intersection_point[1]) / 2.0f;
    
    // 添加左端点（intersection_point[0]）到点云
    pcl::PointXYZ left_pcl_point;
    left_pcl_point.x = intersection_point[0].x();
    left_pcl_point.y = intersection_point[0].y();
    left_pcl_point.z = intersection_point[0].z();
    endpoints_cloud->push_back(left_pcl_point);
    
    // 添加右端点（intersection_point[1]）到点云
    pcl::PointXYZ right_pcl_point;
    right_pcl_point.x = intersection_point[1].x();
    right_pcl_point.y = intersection_point[1].y();
    right_pcl_point.z = intersection_point[1].z();
    endpoints_cloud->push_back(right_pcl_point);
    
    // 添加计算得到的中心点到点云
    pcl::PointXYZ center_pcl_point;
    center_pcl_point.x = center_point.x();
    center_pcl_point.y = center_point.y();
    center_pcl_point.z = center_point.z();
    endpoints_cloud->push_back(center_pcl_point);
    
    logAndCapture("计算得到的中心点: (" + std::to_string(center_point.x()) + ", " + 
              std::to_string(center_point.y()) + ", " + std::to_string(center_point.z()) + ")", "INFO");
}

bool MateriralCartDetect::loadParametersFromYaml(const std::string& config_file_path) {
    if (!cart_detector_para_) {
        logAndCapture("参数指针为空，无法加载YAML配置", "ERROR");
        return false;
    }
    
    OpenCVYamlConfigLoader loader(config_file_path);
    
    if (!loader.isConfigFileExists()) {
        logAndCapture("YAML配置文件不存在: " + config_file_path, "ERROR");
        return false;
    }
    
    bool success = loader.loadParameters(cart_detector_para_);
    
    if (success) {
        // 更新调试参数到成员变量
        enable_debug_ = cart_detector_para_->enable_debug;
        enable_console_output_ = cart_detector_para_->enable_console_output;
        enable_pointcloud_save_ = cart_detector_para_->enable_pointcloud_save;
        debug_output_dir_ = cart_detector_para_->debug_output_dir;
        
        logAndCapture("成功从YAML文件加载参数: " + config_file_path, "INFO");
        logAndCapture("调试参数已更新 - 调试模式:" + std::string(enable_debug_ == "true" ? "开启" : "关闭") +
                  " 控制台输出:" + std::string(enable_console_output_ == "true" ? "开启" : "关闭") +
                  " 点云保存:" + std::string(enable_pointcloud_save_ == "true" ? "开启" : "关闭") +
                  " 输出目录:" + debug_output_dir_, "INFO");
    } else {
        logAndCapture("从YAML文件加载参数失败: " + config_file_path, "ERROR");
    }
    
    return success;
}

Box MateriralCartDetect::computeBoundingBox(const Box& box1, const Box& box2) {
    Box bounding_box;
    
    // 计算X轴的最小外接框
    bounding_box.x_min = std::min(box1.x_min, box2.x_min);
    bounding_box.x_max = std::max(box1.x_max, box2.x_max);
    
    // 计算Y轴的最小外接框
    bounding_box.y_min = std::min(box1.y_min, box2.y_min);
    bounding_box.y_max = std::max(box1.y_max, box2.y_max);
    
    // 计算Z轴的最小外接框
    bounding_box.z_min = std::min(box1.z_min, box2.z_min);
    bounding_box.z_max = std::max(box1.z_max, box2.z_max);
    
    
    return bounding_box;
}

void MateriralCartDetect::setDetectionResultFailed() {
    output_std_infos.angle = 0;
    output_std_infos.is_available = false;
    output_std_infos.normal.normal_x = 0;
    output_std_infos.normal.normal_y = 0;
    output_std_infos.normal.normal_z = 0;
    output_std_infos.x = 0;
    output_std_infos.y = 0;
    output_std_infos.z = 0;
}

void MateriralCartDetect::setDetectionResultSuccess(float x, float y, float angle) {
    output_std_infos.is_available = true;
    output_std_infos.angle = angle;
    output_std_infos.x = x;
    output_std_infos.y = y;
}

// ==================== 调试和日志相关函数实现 ====================

void MateriralCartDetect::setDebugMode(bool enable) {
    enable_debug_ = enable ? "true" : "false";
    cart_detector_para_->enable_debug = enable_debug_;
    logAndCapture("Debug mode " + std::string(enable ? "enabled" : "disabled"), "INFO");
}

void MateriralCartDetect::setConsoleOutput(bool enable) {
    enable_console_output_ = enable ? "true" : "false";
    cart_detector_para_->enable_console_output = enable_console_output_;
    logAndCapture("Console output " + std::string(enable ? "enabled" : "disabled"), "INFO");
}

void MateriralCartDetect::setPointCloudSave(bool enable) {
    enable_pointcloud_save_ = enable ? "true" : "false";
    cart_detector_para_->enable_pointcloud_save = enable_pointcloud_save_;
    logAndCapture("Point cloud save " + std::string(enable ? "enabled" : "disabled"), "INFO");
}

void MateriralCartDetect::setDebugOutputDir(const std::string& dir) {
    debug_output_dir_ = dir;
    cart_detector_para_->debug_output_dir = dir;
    logAndCapture("Debug output directory set to: " + dir, "INFO");
}

bool MateriralCartDetect::isDebugMode() const {
    return enable_debug_ == "true";
}

bool MateriralCartDetect::isConsoleOutputEnabled() const {
    return enable_console_output_ == "true";
}

bool MateriralCartDetect::isPointCloudSaveEnabled() const {
    return enable_pointcloud_save_ == "true";
}

void MateriralCartDetect::logAndCapture(const std::string& message, const std::string& level) {
    // 根据设置决定是否输出到控制台
    if (enable_console_output_ == "true") {
        if (level == "INFO") {
            LOG(INFO) << message;
        } else if (level == "WARNING") {
            LOG(WARNING) << message;
        } else if (level == "ERROR") {
            LOG(ERROR) << message;
        }
    }

    // 同时保存到日志缓冲区（如果调试模式开启）
    if (enable_debug_ == "true") {
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;

        std::stringstream ss;
        ss << "[" << std::put_time(std::localtime(&time_t), "%H:%M:%S") << "." << std::setfill('0')
           << std::setw(3) << ms.count() << "] [" << level << "] " << message;

        log_buffer_.push_back(ss.str());
    }
}

void MateriralCartDetect::savePointCloudDebug(pcl::PointCloud<pcl::PointXYZ>::Ptr cloud, 
                                            const std::string& name, 
                                            const std::string& format) {
    if (enable_pointcloud_save_ != "true") {
        return;
    }

    if (!cloud || cloud->empty()) {
        logAndCapture("Point cloud is null or empty", "ERROR");
        return;
    }

    // 创建调试输出目录
    std::filesystem::create_directories(debug_output_dir_);

    // 生成新的命名格式：时间+编号+原名称+格式
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;

    std::stringstream ss;
    ss << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S") 
       << "_" << std::setfill('0') << std::setw(2) << ms.count()
       << "_" << std::setfill('0') << std::setw(2) << pointcloud_save_counter_++;
    
    if (!name.empty()) {
        ss << "_" << name;
    }
    
    std::string final_filename = debug_output_dir_ + "/" + ss.str();
    
    if (format == "txt") {
        std::ofstream file(final_filename + ".txt");
        if (!file.is_open()) {
            logAndCapture("Failed to create TXT file: " + final_filename + ".txt", "ERROR");
            return;
        }
        
        for (const auto& point : cloud->points) {
            file << point.x << " " << point.y << " " << point.z << std::endl;
        }
        file.close();
        
        logAndCapture("Saved " + std::to_string(cloud->size()) + " points to TXT file: " + final_filename + ".txt", "INFO");
    } else if (format == "ply") {
        if (pcl::io::savePLYFile(final_filename + ".ply", *cloud) != 0) {
            logAndCapture("Failed to save PLY file: " + final_filename + ".ply", "ERROR");
            return;
        }
        
        logAndCapture("Saved " + std::to_string(cloud->size()) + " points to PLY file: " + final_filename + ".ply", "INFO");
    } else {
        logAndCapture("Unsupported file format: " + format, "ERROR");
    }
}

std::string MateriralCartDetect::generateTimestampedFilename(const std::string& base_filename) {
    auto now = std::chrono::system_clock::now();
    auto time_t = std::chrono::system_clock::to_time_t(now);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;

    std::stringstream ss;
    ss << base_filename << "_" << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S") 
       << "." << std::setfill('0') << std::setw(3) << ms.count();
    
    return ss.str();
}

void MateriralCartDetect::saveDetectionLogs(const DetectResultInfoPtr& result) {
    if (enable_debug_ != "true" || current_log_filename_.empty()) {
        return;
    }

    try {
        std::ofstream log_file(current_log_filename_);
        if (!log_file.is_open()) {
            logAndCapture("Failed to open log file for writing: " + current_log_filename_, "ERROR");
            return;
        }

        // 写入日志头信息
        log_file << "料车检测完整分析日志" << std::endl;
        log_file << "==========================================" << std::endl;
        log_file << "日志文件: " << current_log_filename_ << std::endl;
        log_file << std::endl;

        // 写入检测结果摘要
        log_file << "【检测结果摘要】" << std::endl;
        log_file << "检测状态: " << (output_std_infos.is_available ? "✓ 成功检测到料车" : "✗ 未检测到料车") << std::endl;
        if (output_std_infos.is_available) {
            log_file << "检测位置: x=" << output_std_infos.x << ", y=" << output_std_infos.y << " 米" << std::endl;
            log_file << "检测角度: " << output_std_infos.angle << " 弧度 (" << output_std_infos.angle * 180.0 / M_PI << "°)" << std::endl;
        }
        log_file << std::endl;

        // 写入轮子检测信息
        log_file << "【轮子检测信息】" << std::endl;
        if (!result->dual_wheels_points.first.cloud->empty() && !result->dual_wheels_points.second.cloud->empty()) {
            log_file << "双轮检测: ✓ 成功" << std::endl;
            log_file << "左轮中心: [" << result->dual_wheels_points.first.centroid[0] << ", " 
                     << result->dual_wheels_points.first.centroid[1] << ", " 
                     << result->dual_wheels_points.first.centroid[2] << "] 米" << std::endl;
            log_file << "右轮中心: [" << result->dual_wheels_points.second.centroid[0] << ", " 
                     << result->dual_wheels_points.second.centroid[1] << ", " 
                     << result->dual_wheels_points.second.centroid[2] << "] 米" << std::endl;
            log_file << "轮子距离: " << two_wheels_dis << " 米" << std::endl;
        } else {
            log_file << "双轮检测: ✗ 失败" << std::endl;
        }
        log_file << std::endl;

        // 写入料车区域信息
        log_file << "【料车区域信息】" << std::endl;
        log_file << "料车区域范围: X[" << material_cart_box_.material_cart_area.x_min << ", " 
                 << material_cart_box_.material_cart_area.x_max << "], Y["
                 << material_cart_box_.material_cart_area.y_min << ", " 
                 << material_cart_box_.material_cart_area.y_max << "], Z["
                 << material_cart_box_.material_cart_area.z_min << ", " 
                 << material_cart_box_.material_cart_area.z_max << "] 米" << std::endl;
        log_file << "左把手范围: X[" << material_cart_box_.cart_handle_left_range_.x_min << ", " 
                 << material_cart_box_.cart_handle_left_range_.x_max << "], Y["
                 << material_cart_box_.cart_handle_left_range_.y_min << ", " 
                 << material_cart_box_.cart_handle_left_range_.y_max << "], Z["
                 << material_cart_box_.cart_handle_left_range_.z_min << ", " 
                 << material_cart_box_.cart_handle_left_range_.z_max << "] 米" << std::endl;
        log_file << "右把手范围: X[" << material_cart_box_.cart_handle_right_range_.x_min << ", " 
                 << material_cart_box_.cart_handle_right_range_.x_max << "], Y["
                 << material_cart_box_.cart_handle_right_range_.y_min << ", " 
                 << material_cart_box_.cart_handle_right_range_.y_max << "], Z["
                 << material_cart_box_.cart_handle_right_range_.z_min << ", " 
                 << material_cart_box_.cart_handle_right_range_.z_max << "] 米" << std::endl;
        log_file << std::endl;

        // 写入算法参数信息
        log_file << "【算法参数信息】" << std::endl;
        log_file << "ROI裁剪区域: X[" << material_cart_box_.roi_clip_filter_.x_min << ", " 
                 << material_cart_box_.roi_clip_filter_.x_max << "], Y["
                 << material_cart_box_.roi_clip_filter_.y_min << ", " 
                 << material_cart_box_.roi_clip_filter_.y_max << "], Z["
                 << material_cart_box_.roi_clip_filter_.z_min << ", " 
                 << material_cart_box_.roi_clip_filter_.z_max << "] 米" << std::endl;
        log_file << "轮子检测区域: X[" << material_cart_box_.roi_wheels_filter_.x_min << ", " 
                 << material_cart_box_.roi_wheels_filter_.x_max << "], Y["
                 << material_cart_box_.roi_wheels_filter_.y_min << ", " 
                 << material_cart_box_.roi_wheels_filter_.y_max << "], Z["
                 << material_cart_box_.roi_wheels_filter_.z_min << ", " 
                 << material_cart_box_.roi_wheels_filter_.z_max << "] 米" << std::endl;
        log_file << "轮子距离范围: [" << cart_detector_para_->minDistance << ", " 
                 << cart_detector_para_->maxDistance << "] 米" << std::endl;
        log_file << "聚类参数: 容差=" << cart_detector_para_->clusterTolerance 
                 << "m, 最小点数=" << cart_detector_para_->minClusterSize
                 << ", 最大点数=" << cart_detector_para_->maxClusterSize << std::endl;
        log_file << std::endl;

        // 写入点云统计信息
        log_file << "【点云统计信息】" << std::endl;
        log_file << "原始点云数量: " << (original_points ? original_points->size() : 0) << " 个点" << std::endl;
        log_file << "标准坐标系点云数量: " << (std_point ? std_point->size() : 0) << " 个点" << std::endl;
        log_file << "轮子区域点云数量: " << (clip_roi_points_wheels ? clip_roi_points_wheels->size() : 0) << " 个点" << std::endl;
        log_file << "料车区域点云数量: " << (clip_roi_points_cart ? clip_roi_points_cart->size() : 0) << " 个点" << std::endl;
        log_file << "车辆把手点云数量: " << (clip_vehicle_handle ? clip_vehicle_handle->size() : 0) << " 个点" << std::endl;
        log_file << "车辆底盘点云数量: " << (clip_vehicle_chassis ? clip_vehicle_chassis->size() : 0) << " 个点" << std::endl;
        log_file << std::endl;

        // 写入算法内部LOG信息
        log_file << "【算法内部LOG信息】" << std::endl;
        if (!log_buffer_.empty()) {
            for (const auto& log_entry : log_buffer_) {
                log_file << log_entry << std::endl;
            }
        } else {
            log_file << "无日志信息" << std::endl;
        }
        log_file << std::endl;

        // 写入算法关键步骤信息
        log_file << "【算法关键步骤信息】" << std::endl;
        log_file << "1. 点云预处理 - ROI裁剪和坐标变换完成" << std::endl;
        log_file << "2. 轮子检测 - 双轮聚类和距离验证完成" << std::endl;
        log_file << "3. 把手区域计算 - 左右把手范围计算完成" << std::endl;
        log_file << "4. 料车区域提取 - ROI区域点云提取完成" << std::endl;
        log_file << "5. 平面分析 - 车辆把手和底盘平面分析完成" << std::endl;
        log_file << "6. 边界点提取 - 平面边界点检测完成" << std::endl;
        if (output_std_infos.is_available) {
            log_file << "7. 位姿计算 - 最终检测结果计算完成" << std::endl;
        }
        log_file << std::endl;

        // 添加结束标记
        auto now = std::chrono::system_clock::now();
        auto time_t = std::chrono::system_clock::to_time_t(now);
        log_file << "检测结束时间: " << std::ctime(&time_t);
        log_file << "=============== 料车检测日志结束 ===============" << std::endl;

        log_file.close();
        logAndCapture("Enhanced detection logs saved to: " + current_log_filename_, "INFO");

    } catch (const std::exception& e) {
        logAndCapture("Error saving detection logs: " + std::string(e.what()), "ERROR");
    }
}

}  // namespace perception

