// 检测器实现（按 skill 组织形式放在 impl/）
#include "xxx_detect.h"

namespace perception {

bool XxxDetector::init(const XxxParams& params) {
    params_ = params;
    debug_helper_ = DebugHelper::create(params_.debug_dir);
    debug_helper_->setEnable(params_.enable_debug);
    initialized_ = true;
    return true;
}

bool XxxDetector::detect(const PointCloudPtr& input_cloud, XxxResult& result) {
    if (!initialized_) return false;

    detect_count_++;
    if (diag.save_every_n > 1 && (detect_count_ % diag.save_every_n != 0)) {
        diag.full_trace = false;
    }

    resetRunContext();
    current_run_.run_id = debug_helper_->generateRunId();
    current_run_.start_time = std::chrono::steady_clock::now();
    current_run_.input_summary = "points: " + std::to_string(input_cloud->size());

    PointCloudPtr working = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

    RUN_STAGE("Preprocess", preprocess, input_cloud, working);
    RUN_STAGE("Core", coreAlgorithm, working, result);
    RUN_STAGE("Postprocess", postprocess, result);

    finalizeRun(result);
    last_result_ = result;
    return result.success;
}

void XxxDetector::resetRunContext() {
    current_run_ = RunContext();
    current_run_.detailed_log << "=== XxxDetector Trace ===\n";
}

void XxxDetector::addDuration(const std::string& stage, double ms) {
    current_run_.durations.emplace_back(stage, ms);
}

void XxxDetector::saveCloud(const PointCloudPtr& cloud, const std::string& name) {
    if (!diag.full_trace || !diag.save_all_clouds) return;
    if (debug_helper_->saveCloud(cloud, current_run_.run_id, name)) {
        std::string path = debug_helper_->makeFullPath(current_run_.run_id, name);
        current_run_.saved_paths.push_back(path);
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

    if (diag.full_trace) {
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
    (void)in;
    (void)result;
    return true;
}

bool XxxDetector::core_fast(const PointCloudPtr& in, XxxResult& result) {
    (void)in;
    (void)result;
    return true;
}

bool XxxDetector::core_accurate(const PointCloudPtr& in, XxxResult& result) {
    (void)in;
    (void)result;
    return true;
}

}  // namespace perception
