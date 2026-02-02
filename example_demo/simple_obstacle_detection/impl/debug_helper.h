// 调试辅助（必选，按 skill 组织形式放在 impl/）
#pragma once

#include <string>
#include <memory>
#include <chrono>
#include <sstream>
#include <iomanip>
#include <functional>
#include <fstream>
#include <filesystem>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/ply_io.h>
#include <glog/logging.h>

namespace perception {

class DebugHelper {
public:
    class ScopedTimer {
    public:
        using Clock = std::chrono::steady_clock;
        ScopedTimer(const std::string& name, std::function<void(double)> callback = nullptr)
            : name_(name), start_(Clock::now()), callback_(callback) {}
        ~ScopedTimer() {
            double ms = std::chrono::duration<double, std::milli>(Clock::now() - start_).count();
            if (callback_) callback_(ms);
        }
        double elapsed_ms() const {
            return std::chrono::duration<double, std::milli>(Clock::now() - start_).count();
        }
    private:
        std::string name_;
        Clock::time_point start_;
        std::function<void(double)> callback_;
    };

    static std::shared_ptr<DebugHelper> create(const std::string& base_dir = "./trace") {
        return std::shared_ptr<DebugHelper>(new DebugHelper(base_dir));
    }

    void setEnable(bool enable) { enabled_ = enable; }
    bool isEnabled() const { return enabled_; }

    std::string generateRunId() const {
        auto now = std::chrono::system_clock::now();
        auto t = std::chrono::system_clock::to_time_t(now);
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000;
        std::stringstream ss;
        ss << std::put_time(std::localtime(&t), "%Y%m%d_%H%M%S") << "_" << std::setfill('0') << std::setw(3) << ms;
        return ss.str();
    }

    std::string makeFullPath(const std::string& run_id, const std::string& name) const {
        std::filesystem::create_directories(base_dir_ + "/" + run_id);
        return base_dir_ + "/" + run_id + "/" + name + ".ply";
    }

    bool saveCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
                   const std::string& run_id, const std::string& name) const {
        if (!enabled_ || !cloud || cloud->empty()) return false;
        std::string path = makeFullPath(run_id, name);
        if (pcl::io::savePLYFileBinary(path, *cloud) == 0) {
            LOG(INFO) << "Saved cloud: " << path << " (" << cloud->size() << " points)";
            return true;
        }
        return false;
    }

    void saveDetectionLog(const std::string& content, const std::string& detector_name, const std::string& run_id) const {
        if (!enabled_) return;
        std::string path = base_dir_ + "/" + run_id + "/" + detector_name + "_full_log.txt";
        std::ofstream file(path);
        if (file.is_open()) {
            file << content;
            file.close();
            LOG(INFO) << "Full trace log saved: " << path;
        }
    }

private:
    explicit DebugHelper(const std::string& base_dir) : base_dir_(base_dir) {}
    std::string base_dir_;
    bool enabled_ = true;
};

}  // namespace perception
