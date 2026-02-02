#include "xxx_yaml_config_loader.h"

#include "xxx_detect_para.h"

#include <filesystem>
#include <glog/logging.h>

namespace perception {

XxxYamlConfigLoader::XxxYamlConfigLoader(std::string config_file_path)
    : config_file_path_(std::move(config_file_path)) {}

bool XxxYamlConfigLoader::isConfigFileExists() const {
    return std::filesystem::exists(config_file_path_);
}

const std::string& XxxYamlConfigLoader::getConfigFilePath() const {
    return config_file_path_;
}

bool XxxYamlConfigLoader::loadParameters(XxxParams* params) const {
    if (!params) {
        LOG(ERROR) << "XxxYamlConfigLoader::loadParameters: params is null";
        return false;
    }

    if (!isConfigFileExists()) {
        LOG(WARNING) << "YAML config not found: " << config_file_path_;
        return false;
    }

    cv::FileStorage fs;
    if (!fs.open(config_file_path_, cv::FileStorage::READ)) {
        LOG(ERROR) << "Failed to open YAML config: " << config_file_path_;
        return false;
    }

    // debug
    cv::FileNode debug = fs["debug"];
    if (!debug.empty()) {
        readOptional(debug, "enable_debug", &params->enable_debug);
        readOptional(debug, "debug_dir", &params->debug_dir);
    } else {
        readOptional(fs.root(), "enable_debug", &params->enable_debug);
        readOptional(fs.root(), "debug_dir", &params->debug_dir);
    }
    
        // diag (detector-level)
        // 注意：diag 不属于 params，本 loader 只负责 params；diag 的加载在 detector::init() 中完成。

    // strategy
    readOptional(fs.root(), "strategy", &params->strategy);

    // 示例业务参数
    readOptional(fs.root(), "voxel_size", &params->voxel_size);

    return true;
}

template <typename T>
bool XxxYamlConfigLoader::readOptional(const cv::FileNode& node, const std::string& key, T* out) {
    return readValue(node, key, out);
}

template <typename T>
bool XxxYamlConfigLoader::readValue(const cv::FileNode& node, const std::string& key, T* out) {
    if (!out) return false;
    if (node.empty()) return false;

    cv::FileNode v = node[key];
    if (v.empty()) return false;

    try {
        v >> *out;
        return true;
    } catch (const cv::Exception& e) {
        LOG(WARNING) << "Failed to read key '" << key << "' from YAML node. cv::Exception: " << e.what();
        return false;
    }
}

template bool XxxYamlConfigLoader::readOptional<bool>(const cv::FileNode&, const std::string&, bool*);
template bool XxxYamlConfigLoader::readOptional<int>(const cv::FileNode&, const std::string&, int*);
template bool XxxYamlConfigLoader::readOptional<float>(const cv::FileNode&, const std::string&, float*);
template bool XxxYamlConfigLoader::readOptional<double>(const cv::FileNode&, const std::string&, double*);
template bool XxxYamlConfigLoader::readOptional<std::string>(const cv::FileNode&, const std::string&, std::string*);

}  // namespace perception
