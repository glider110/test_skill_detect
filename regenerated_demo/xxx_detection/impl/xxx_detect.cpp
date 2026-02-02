// 检测器实现（按 skill 组织形式放在 impl/）
#include "xxx_detect.h"
#include "xxx_yaml_config_loader.h"

#include <opencv2/core.hpp>

namespace perception {

bool XxxDetector::init(const XxxParams& params) {
    // 参数优先级约定：
    // 1) 调用方传入 params 作为默认值（代码/模块 para）
    // 2) 若 params.yaml_config_path 非空，且 YAML 加载成功，则仅覆盖 YAML 中存在的 key
    params_ = params;

    // 可选：在这里调用 params_.loadFromYaml(params_.yaml_config_path)
    // 推荐实现为 OpenCV FileStorage Loader（见 skill 文档与模板 xxx_yaml_config_loader）。
    // 先用 OpenCV FileStorage 覆盖 params_
    if (!params.yaml_config_path.empty()) {
        XxxYamlConfigLoader loader(params.yaml_config_path);
        (void)loader.loadParameters(&params_);

        // 额外读取 detector 级别的 diag 配置
        cv::FileStorage fs;
        if (fs.open(params.yaml_config_path, cv::FileStorage::READ)) {
            cv::FileNode d = fs["diag"];
            if (!d.empty()) {
                try {
                    d["full_trace"] >> diag.full_trace;
                    d["save_all_clouds"] >> diag.save_all_clouds;
                    d["save_every_n"] >> diag.save_every_n;
                } catch (const cv::Exception& e) {
                    LOG(WARNING) << "Failed to read diag from YAML. cv::Exception: " << e.what();
                }
            }
        }
    }

    debug_helper_ = DebugHelper::create(params_.debug_dir);
    debug_helper_->setEnable(params_.enable_debug);

    LOG(INFO) << "[XxxDetector::init] enable_debug=" << (params_.enable_debug ? "true" : "false")
              << ", debug_dir=" << params_.debug_dir
              << ", yaml_config_path=" << params_.yaml_config_path;

    // 约定：enable_debug=true 时，默认打开 trace + 点云落盘，避免“开了 debug 但没任何输出”的困惑。
    // 如业务需要更细粒度控制，可由上层在 init() 后修改 detector.diag。
    if (params_.enable_debug) {
        diag.full_trace = true;
        diag.save_all_clouds = true;
        if (diag.save_every_n <= 0) diag.save_every_n = 1;
    }

    LOG(INFO) << "[XxxDetector::init] diag.full_trace=" << (diag.full_trace ? "true" : "false")
              << ", diag.save_all_clouds=" << (diag.save_all_clouds ? "true" : "false")
              << ", diag.save_every_n=" << diag.save_every_n;
    initialized_ = true;
    return true;
}

bool XxxDetector::detect(const PointCloudPtr& input_cloud, XxxResult& result) {
    result = XxxResult{};

    if (!initialized_) {
        setResultFailed(result, "Detector not initialized");
        return false;
    }

    if (!input_cloud || input_cloud->empty()) {
        setResultFailed(result, "Input cloud is empty");
        return false;
    }

    result.input_point_count = static_cast<int>(input_cloud->size());
    result.strategy_used = params_.strategy;

    detect_count_++;
    // 约定：enable_debug=true 时，至少本次 run 产出 full_log.txt；是否按频率采样仍由 save_every_n 控制。
    // 同时允许上层通过 diag.full_trace 进一步打开更细粒度的 trace。
    const bool debug_enabled = (debug_helper_ && debug_helper_->isEnabled());
    const bool should_sample = (diag.save_every_n <= 1 || (detect_count_ % diag.save_every_n == 0));
    enable_trace_this_run_ = (debug_enabled || diag.full_trace) && should_sample;

    // 如果开启了 trace，但还没打开保存点云开关，则在 debug 模式下默认打开，避免“只有日志没点云”。
    if (enable_trace_this_run_ && debug_enabled) {
        diag.save_all_clouds = true;
    }

    resetRunContext();
    current_run_.run_id = debug_helper_->generateRunId("xxx");

    if (enable_trace_this_run_) {
        LOG(INFO) << "[XxxDetector::detect] run_id=" << current_run_.run_id
                  << ", debug_dir=" << params_.debug_dir
                  << ", save_all_clouds=" << (diag.save_all_clouds ? "true" : "false");
    }
    current_run_.start_time = std::chrono::steady_clock::now();
    current_run_.input_summary = "points: " + std::to_string(input_cloud->size());

    PointCloudPtr working = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

    RUN_STAGE("Preprocess", preprocess, input_cloud, working);
    RUN_STAGE("Core", coreAlgorithm, working, result);
    RUN_STAGE("Postprocess", postprocess, result);

    // 将阶段耗时写入结果，便于上层统计
    result.stage_timings_ms = current_run_.durations;

    // 总耗时
    result.timing.total_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - current_run_.start_time).count();

    finalizeRun(result);
    last_result_ = result;
    // 约定：detect() 返回“流程是否正常执行”。业务是否检测到目标由 result.success 表达。
    return true;
}

void XxxDetector::resetRunContext() {
    current_run_ = RunContext();
    current_run_.detailed_log << "=== XxxDetector Trace ===\n";
}

void XxxDetector::addDuration(const std::string& stage, double ms) {
    current_run_.durations.emplace_back(stage, ms);
}

void XxxDetector::saveCloud(const PointCloudPtr& cloud, const std::string& name) {
    if (!enable_trace_this_run_ || !diag.save_all_clouds) return;
    if (debug_helper_->saveCloud(cloud, current_run_.run_id, name)) {
        std::string path = debug_helper_->makeFullPath(current_run_.run_id, name);
        current_run_.saved_paths.push_back(path);
    }
}

void XxxDetector::setResultFailed(XxxResult& result, const std::string& error_msg) {
    result.success = false;
    result.error_message = error_msg;
    if (enable_trace_this_run_) {
        current_run_.detailed_log << "ERROR: " << error_msg << "\n";
    }
}

void XxxDetector::finalizeRun(const XxxResult& result) {
    double total_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - current_run_.start_time).count();

    std::stringstream& log = current_run_.detailed_log;
    log << "Run ID: " << current_run_.run_id << "\n";
    log << "Input: " << current_run_.input_summary << "\n";
    log << "Output: " << result.toString() << "\n";
    log << "Total time: " << std::fixed << std::setprecision(2) << total_ms << " ms\n\n";
    log << "Stage timings:\n";
    for (auto& [name, ms] : current_run_.durations) {
        log << "  " << std::left << std::setw(15) << name << ": "
            << std::right << std::setw(8) << std::fixed << std::setprecision(2) << ms << " ms\n";
    }
    if (!current_run_.saved_paths.empty()) {
        log << "\nSaved intermediate clouds:\n";
        for (const auto& p : current_run_.saved_paths) log << "  " << p << "\n";
    }

    if (enable_trace_this_run_) {
        debug_helper_->saveDetectionLog(log.str(), "XxxDetector", current_run_.run_id);
    }
}

bool XxxDetector::preprocess(const PointCloudPtr& in, PointCloudPtr& out) {
    *out = *in;
    saveCloud(out, "01_preprocessed");
    return true;
}

bool XxxDetector::coreAlgorithm(const PointCloudPtr& in, XxxResult& result) {
    if (params_.strategy == "fast") return core_fast(in, result);
    if (params_.strategy == "accurate") return core_accurate(in, result);
    return core_default(in, result);
}

bool XxxDetector::postprocess(XxxResult& result) {
    saveCloud(result.final_cloud, "99_final");
    return true;
}

bool XxxDetector::core_default(const PointCloudPtr& in, XxxResult& result) {
    // 默认实现：把输入点云作为最终点云输出，确保调试落盘与最小可用性。
    // 真实算法应在这里填充 result.success / confidence / position 等业务字段。
    result.success = true;
    result.final_cloud = in;
    return true;
}

bool XxxDetector::core_fast(const PointCloudPtr& in, XxxResult& result) {
    // 示例：fast 策略下同样给出最小可用输出。
    result.success = true;
    result.final_cloud = in;
    return true;
}

bool XxxDetector::core_accurate(const PointCloudPtr& in, XxxResult& result) {
    // 示例：accurate 策略下同样给出最小可用输出。
    result.success = true;
    result.final_cloud = in;
    return true;
}

}  // namespace perception
