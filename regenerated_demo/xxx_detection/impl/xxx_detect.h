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

#include "xxx_detect_para.h"
#include "debug_helper.h"

namespace perception {

using PointCloudPtr = pcl::PointCloud<pcl::PointXYZ>::Ptr;

class XxxDetector {
public:
    using Ptr = std::shared_ptr<XxxDetector>;

    struct DiagConfig {
        bool full_trace = false;
        bool save_all_clouds = false;
        int save_every_n = 1;
    } diag;

    XxxDetector() = default;
    ~XxxDetector() = default;

    bool init(const XxxParams& params);
    bool detect(const PointCloudPtr& input_cloud, XxxResult& result);

    const XxxResult& lastResult() const { return last_result_; }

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
    void finalizeRun(const XxxResult& result);
    void setResultFailed(XxxResult& result, const std::string& error_msg);

    bool preprocess(const PointCloudPtr& in, PointCloudPtr& out);
    bool coreAlgorithm(const PointCloudPtr& in, XxxResult& result);
    bool postprocess(XxxResult& result);

    bool core_default(const PointCloudPtr& in, XxxResult& result);
    bool core_fast(const PointCloudPtr& in, XxxResult& result);
    bool core_accurate(const PointCloudPtr& in, XxxResult& result);

#define RUN_STAGE(stage_name, func, ...) do { \
        const char* const _stage_name = (stage_name); \
        bool stage_ok = false; \
        { \
            auto timer = DebugHelper::ScopedTimer(_stage_name, [this, _stage_name](double ms){ addDuration(_stage_name, ms); }); \
            if (enable_trace_this_run_) current_run_.detailed_log << "\n[" << _stage_name << "] 开始\n"; \
            stage_ok = func(__VA_ARGS__); \
            if (enable_trace_this_run_) current_run_.detailed_log << "[" << _stage_name << "] 结束 " \
                << std::fixed << std::setprecision(2) << timer.elapsed_ms() << " ms\n"; \
        } \
        if (!stage_ok) { \
            if (enable_trace_this_run_) current_run_.detailed_log << "[" << _stage_name << "] FAILED\n"; \
            return false; \
        } \
    } while(0)

    XxxParams params_;
    std::shared_ptr<DebugHelper> debug_helper_;
    PointCloudPtr cache_input_;
    XxxResult last_result_;
    bool initialized_ = false;
    int detect_count_ = 0;
    bool enable_trace_this_run_ = false;
};

}  // namespace perception
