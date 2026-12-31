//
// Reconstruct3D — YAML calibration reader (OpenCV FileStorage), implementation.
//
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

#include <opencv2/core.hpp>

#include "core/types.h"
#include "io/io_util.h"
#include "writers.h"

namespace reconstruct3d::io {
namespace {

Result<::reconstruct3d::CameraModel> parse(const std::string& path) {
    cv::FileStorage fs(path, cv::FileStorage::READ);
    if (!fs.isOpened()) {
        return Result<::reconstruct3d::CameraModel>::err(
            IoError::invalid_calibration, "cannot open calibration YAML: " + path);
    }

    ::reconstruct3d::CameraModel cam;

    const cv::FileNode k_node = fs["K"];
    if (k_node.empty()) {
        return Result<::reconstruct3d::CameraModel>::err(
            IoError::invalid_calibration, "calibration missing K");
    }
    cv::Mat k_mat;
    k_node >> k_mat;
    if (k_mat.rows != 3 || k_mat.cols != 3) {
        return Result<::reconstruct3d::CameraModel>::err(
            IoError::invalid_calibration, "calibration K is not 3x3");
    }
    cam.K << k_mat.at<double>(0, 0), k_mat.at<double>(0, 1), k_mat.at<double>(0, 2),
              k_mat.at<double>(1, 0), k_mat.at<double>(1, 1), k_mat.at<double>(1, 2),
              k_mat.at<double>(2, 0), k_mat.at<double>(2, 1), k_mat.at<double>(2, 2);

    const cv::FileNode dist_node = fs["distortion"];
    if (!dist_node.empty()) dist_node >> cam.distortion;

    if (!fs["image_width"].empty()) cam.image_size.width = static_cast<int>(fs["image_width"]);
    if (!fs["image_height"].empty()) cam.image_size.height = static_cast<int>(fs["image_height"]);
    if (!fs["camera_model"].empty())
        cam.model_name = fs["camera_model"].string();

    if (cam.image_size.width <= 0 || cam.image_size.height <= 0) {
        return Result<::reconstruct3d::CameraModel>::err(
            IoError::invalid_calibration, "calibration has invalid image size");
    }
    return Result<::reconstruct3d::CameraModel>::ok(cam);
}

}  // namespace

Result<::reconstruct3d::CameraModel> YamlCalibrationReader::read(
    const std::filesystem::path& path) {
    std::error_code ec;
    if (!std::filesystem::exists(path, ec)) {
        return Result<::reconstruct3d::CameraModel>::err(
            IoError::file_not_found, "calibration not found: " + path.string());
    }
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        return Result<::reconstruct3d::CameraModel>::err(
            IoError::permission_denied, "cannot open calibration: " + path.string());
    }
    // Validate that the file is non-empty and parseable by OpenCV via the path.
    std::stringstream buf;
    buf << in.rdbuf();
    if (buf.str().empty()) {
        return Result<::reconstruct3d::CameraModel>::err(
            IoError::corrupted_file, "calibration file is empty: " + path.string());
    }
    return parse(path.string());
}

std::string YamlCalibrationReader::extension() const { return ".yml"; }

}  // namespace reconstruct3d::io