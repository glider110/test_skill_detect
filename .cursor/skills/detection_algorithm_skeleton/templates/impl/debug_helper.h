// 调试辅助（可选，按 skill 组织形式放在 impl/）
#pragma once

#include <string>
        // 
#include <chrono>
#include <sstream>
#include <iomanip>
#include <functional>
#include <fstream>
#include <filesystem>
#include <system_error>
#include <atomic>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/ply_io.h>
#include <glog/logging.h>

namespace perception {

class DebugHelper {
public:
    class ScopedTimer {
    public:
        // 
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

    // 生成当前 run 的唯一 id。
    // 注意：默认实现考虑了并发安全（避免使用非线程安全的 std::localtime）。
    std::string generateRunId(const std::string& prefix = "") const {
        auto now = std::chrono::system_clock::now();
        auto t = std::chrono::system_clock::to_time_t(now);
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000;

    // thread-safe localtime
    std::tm tm_buf{};
#if defined(_POSIX_VERSION)
    localtime_r(&t, &tm_buf);
#else
    tm_buf = *std::localtime(&t);
#endif

    uint32_t seq = seq_.fetch_add(1, std::memory_order_relaxed);

    std::stringstream ss;
    if (!prefix.empty()) ss << prefix << "_";
    ss << std::put_time(&tm_buf, "%Y%m%d_%H%M%S")
       << "_" << std::setfill('0') << std::setw(3) << ms
       << "_" << std::setfill('0') << std::setw(4) << seq;
    return ss.str();
    }

    std::string makeFullPath(const std::string& run_id, const std::string& name) const {
        std::filesystem::path dir = std::filesystem::path(base_dir_) / run_id;
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        if (ec) {
            LOG(ERROR) << "Failed to create trace dir: " << dir.string() << ", error=" << ec.message();
        }
        return (dir / (name + ".ply")).string();
    }

    bool saveCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud,
                   const std::string& run_id, const std::string& name) const {
        if (!enabled_ || !cloud || cloud->empty()) return false;
        std::string path = makeFullPath(run_id, name);
        const int ret = pcl::io::savePLYFileBinary(path, *cloud);
        if (ret == 0) {
            LOG(INFO) << "Saved cloud: " << path << " (" << cloud->size() << " points)";
            return true;
        }
        LOG(ERROR) << "Failed to save cloud (ret=" << ret << "): " << path
                   << " (" << cloud->size() << " points)";
        return false;
    }

    void saveDetectionLog(const std::string& content, const std::string& detector_name, const std::string& run_id) const {
        if (!enabled_) return;
        std::filesystem::path dir = std::filesystem::path(base_dir_) / run_id;
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        if (ec) {
            LOG(ERROR) << "Failed to create trace dir: " << dir.string() << ", error=" << ec.message();
            return;
        }
        std::string path = (dir / (detector_name + "_full_log.txt")).string();
        std::ofstream file(path);
        if (file.is_open()) {
            file << content;
            file.close();
            LOG(INFO) << "Full trace log saved: " << path;
        } else {
            LOG(ERROR) << "Failed to open trace log file for writing: " << path;
        }
    }

private:
    explicit DebugHelper(const std::string& base_dir) : base_dir_(base_dir) {}
    std::string base_dir_;
    bool enabled_ = true;
    inline static std::atomic<uint32_t> seq_{0};
};

}  // namespace perception
