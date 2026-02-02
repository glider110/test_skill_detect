/*
 * 检测算法单元测试模版
 * 使用方式：复制到算法目录并重命名为 xxx_detect_test.cpp，替换命名空间、类型名与用例逻辑。
 */

#include <glog/logging.h>
#include <gtest/gtest.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <memory>
#include <vector>
#include <filesystem>
#include <fstream>
#include <opencv2/core.hpp>

// 【填空】替换为你的算法头路径与基类/点云头
// #include "modules/point_cloud_process/algorithm/xxx_detection/impl/xxx_detect.h"
// #include "modules/point_cloud_process/algorithm/point_process_base_struct.h"
#include "impl/xxx_detect.h"
#include "impl/xxx_detect_para.h"

namespace perception {

using PointCloudPtr = pcl::PointCloud<pcl::PointXYZ>::Ptr;

// 【可选】生成模拟点云，供主流程用例使用
static PointCloudPtr generateMockPointCloud() {
    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    for (int i = 0; i < 100; ++i) {
        pcl::PointXYZ pt;
        pt.x = static_cast<float>(i) * 0.01f;
        pt.y = 0.0f;
        pt.z = 0.0f;
        cloud->push_back(pt);
    }
    return cloud;
}

TEST(XxxDetectorTest, EmptyInput) {
    XxxDetector detector;
    XxxParams params;
    // 允许默认开启调试（写日志/点云）。如需避免测试产生文件，可在这里显式关闭。
    ASSERT_TRUE(detector.init(params));

    PointCloudPtr empty_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    XxxResult result;
    bool ok = detector.detect(empty_cloud, result);
    EXPECT_FALSE(ok);
    EXPECT_FALSE(result.success);
    // 推荐：失败原因写入 result.error_message
    // EXPECT_FALSE(result.error_message.empty());
}

TEST(XxxDetectorTest, InitSetInputDetectGetLastResult) {
    XxxParams params;
    // 允许默认开启调试（写日志/点云）。如需避免测试产生文件，可在这里显式关闭。
    // 调试相关配置放在 YAML 里（见 config/xxx_detect_params.yaml）
    params.yaml_config_path = "/home/std/project/test_skill_detect/regenerated_demo/xxx_detection/config/xxx_detect_params.yaml";
    params.voxel_size = 0.05f;

    ASSERT_TRUE(std::filesystem::exists(params.yaml_config_path))
        << "YAML not found: " << params.yaml_config_path;
    ASSERT_GT(std::filesystem::file_size(params.yaml_config_path), 0u)
        << "YAML is empty: " << params.yaml_config_path;

    XxxDetector detector;
    try {
        ASSERT_TRUE(detector.init(params));
    } catch (const cv::Exception& e) {
        FAIL() << "OpenCV exception in init(): " << e.what();
    } catch (const std::exception& e) {
        FAIL() << "std::exception in init(): " << e.what();
    }

    PointCloudPtr cloud = generateMockPointCloud();
    XxxResult result;
    bool ok = detector.detect(cloud, result);

    // 约定：ok 表示流程运行是否正常；result.success 表示业务结果是否有效
    ASSERT_TRUE(ok);
    // EXPECT_TRUE(result.success);
    EXPECT_GE(result.timing.total_ms, 0.0);
    // 【填空】按你的 Result 字段补充断言，例如：
    // EXPECT_GT(result.confidence, 0.0f);
    // EXPECT_TRUE(result.final_cloud != nullptr);
}

TEST(XxxDetectorTest, YamlOverridesParams) {
    // 写一个临时 YAML，验证 OpenCV FileStorage 覆盖式加载逻辑
    std::filesystem::path temp_dir = std::filesystem::temp_directory_path() / "xxx_yaml_test";
    std::filesystem::create_directories(temp_dir);
    std::filesystem::path yaml_path = temp_dir / "params.yaml";
    {
        std::ofstream f(yaml_path);
        ASSERT_TRUE(f.is_open());
        f << "%YAML:1.0\n";
        f << "debug:\n";
        f << "  enable_debug: 1\n";
        f << "  debug_dir: \"./trace/from_yaml\"\n";
        f << "strategy: \"fast\"\n";
        f << "voxel_size: 0.12\n";
    }

    XxxParams params;
    params.enable_debug = true;
    params.debug_dir = "./trace/from_code";
    params.strategy = "default";
    params.voxel_size = 0.01f;
    params.yaml_config_path = yaml_path.string();

    XxxDetector detector;
    ASSERT_TRUE(detector.init(params));

    // 这里用一次 detect 来间接验证 init() 内部 params_ 被 YAML 覆盖（如 result.strategy_used）
    PointCloudPtr cloud = generateMockPointCloud();
    XxxResult result;
    ASSERT_TRUE(detector.detect(cloud, result));
    EXPECT_EQ(result.strategy_used, "fast");
}

// 【可选】主流程用例：用模拟数据验证检测结果合理性
// TEST(XxxDetectorTest, DetectWithMockData) {
//     XxxDetector detector;
//     ASSERT_TRUE(detector.init(XxxParams{}));
//     PointCloudPtr cloud = generateMockPointCloud();
//     XxxResult result;
//     ASSERT_TRUE(detector.detect(cloud, result));
//     EXPECT_TRUE(result.success);
//     // 按业务补充几何/数量等断言
// }

}  // namespace perception
