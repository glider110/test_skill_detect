// 参数与结果定义（按 skill 组织形式放在 impl/）
#pragma once

#include <memory>
#include <string>
#include <sstream>
#include <iomanip>
#include <Eigen/Dense>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace perception {

// 可选：若希望直接在 para.h 提供 loadFromYaml 的默认实现，可在你的项目中把它移到 .cpp。
// 这里仅给出声明；推荐实现见 templates/impl/xxx_yaml_config_loader.*

struct XxxParams {
    bool enable_debug = false;
    std::string debug_dir = "./trace/xxx";
    std::string strategy = "default";  // default / fast / accurate / v2 ...

    // 可选：从 YAML 覆盖参数（OpenCV FileStorage Loader 推荐实现）
    // 约定：上层传入 params 作为默认值；若 yaml_config_path 非空且加载成功，则用 YAML 覆盖存在的 key。
    std::string yaml_config_path;

    // 你的业务参数
    float voxel_size = 0.05f;
    // ...

    // 参数合法性校验（推荐在 init/detect 前调用，失败时返回 false 并填充 err）
    bool validate(std::string* err) const {
        (void)err;
        return true;
    }

    // 可选：从 YAML 覆盖参数（OpenCV FileStorage Loader 推荐实现）。
    // 这里仅给出“可覆盖”的接口形状，避免头文件循环依赖；默认返回 false。
    // 你可以在 .cpp 中 include "xxx_yaml_config_loader.h" 并实现真正的覆盖逻辑。
    bool loadFromYaml(const std::string& /*path*/) { return false; }
};

struct XxxResult {
    // 注意：detect() 的返回值建议表示“流程是否正常执行”；
    // result.success 表示“业务上是否成功检测到目标/输出有效”。两者不必强绑定。
    bool success = false;
    std::string error_message;
    float confidence = 0.0f;
    std::string strategy_used;

    // 建议保留输入/输出统计，便于线上监控与调参
    int input_point_count = 0;
    int filtered_point_count = 0;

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

    // 可选：保留每个 stage 的耗时明细（与 RUN_STAGE 对应）
    std::vector<std::pair<std::string, double>> stage_timings_ms;

    std::string toString() const {
        std::stringstream ss;
        ss << "success=" << (success ? "true" : "false");
        if (!success && !error_message.empty()) ss << ", error=" << error_message;
        if (!strategy_used.empty()) ss << ", strategy=" << strategy_used;
        ss << ", total_ms=" << std::fixed << std::setprecision(2) << timing.total_ms;
        return ss.str();
    }
};

}  // namespace perception
