#pragma once

#include <opencv2/core.hpp>
#include <string>

namespace perception {

class XxxParams;

// OpenCV FileStorage YAML 加载器（覆盖式加载：只覆盖存在的 key；不存在的 key 保留 params 当前值）
class XxxYamlConfigLoader {
public:
    explicit XxxYamlConfigLoader(std::string config_file_path);

    bool isConfigFileExists() const;
    const std::string& getConfigFilePath() const;

    bool loadParameters(XxxParams* params) const;

private:
    template <typename T>
    static bool readOptional(const cv::FileNode& node, const std::string& key, T* out);

    template <typename T>
    static bool readValue(const cv::FileNode& node, const std::string& key, T* out);

    std::string config_file_path_;
};

}  // namespace perception
