//
// Reconstruct3D — WriterRegistry implementation.
//

#include "io/registry.h"

#include <algorithm>
#include <cctype>
#include <utility>

namespace reconstruct3d::io {

std::string WriterRegistry::normalize_extension(const std::filesystem::path& path) {
    std::string ext = path.extension().string();
    if (ext.empty()) ext = path.filename().string();  // handle bare ".ply"
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (ext.empty()) return ext;
    if (ext.front() != '.') ext.insert(ext.begin(), '.');
    return ext;
}

void WriterRegistry::register_point_cloud_writer(std::string extension,
                                                PointCloudWriterFactory factory) {
    point_cloud_writers_[normalize_extension(std::filesystem::path{extension})] =
        std::move(factory);
}

void WriterRegistry::register_mesh_writer(std::string extension,
                                         MeshWriterFactory factory) {
    mesh_writers_[normalize_extension(std::filesystem::path{extension})] =
        std::move(factory);
}

void WriterRegistry::register_trajectory_writer(std::string extension,
                                               TrajectoryWriterFactory factory) {
    trajectory_writers_[normalize_extension(std::filesystem::path{extension})] =
        std::move(factory);
}

void WriterRegistry::register_report_writer(std::string extension,
                                           ReportWriterFactory factory) {
    report_writers_[normalize_extension(std::filesystem::path{extension})] =
        std::move(factory);
}

Result<std::unique_ptr<IPointCloudWriter>> WriterRegistry::make_point_cloud_writer(
    const std::filesystem::path& path) const {
    auto it = point_cloud_writers_.find(normalize_extension(path));
    if (it == point_cloud_writers_.end()) {
        return Result<std::unique_ptr<IPointCloudWriter>>::err(
            IoError::unsupported_format,
            "no point cloud writer for extension '" + path.extension().string() + "'");
    }
    return Result<std::unique_ptr<IPointCloudWriter>>::ok(it->second());
}

Result<std::unique_ptr<IMeshWriter>> WriterRegistry::make_mesh_writer(
    const std::filesystem::path& path) const {
    auto it = mesh_writers_.find(normalize_extension(path));
    if (it == mesh_writers_.end()) {
        return Result<std::unique_ptr<IMeshWriter>>::err(
            IoError::unsupported_format,
            "no mesh writer for extension '" + path.extension().string() + "'");
    }
    return Result<std::unique_ptr<IMeshWriter>>::ok(it->second());
}

Result<std::unique_ptr<ITrajectoryWriter>> WriterRegistry::make_trajectory_writer(
    const std::filesystem::path& path) const {
    auto it = trajectory_writers_.find(normalize_extension(path));
    if (it == trajectory_writers_.end()) {
        return Result<std::unique_ptr<ITrajectoryWriter>>::err(
            IoError::unsupported_format,
            "no trajectory writer for extension '" + path.extension().string() + "'");
    }
    return Result<std::unique_ptr<ITrajectoryWriter>>::ok(it->second());
}

Result<std::unique_ptr<IReportWriter>> WriterRegistry::make_report_writer(
    const std::filesystem::path& path) const {
    auto it = report_writers_.find(normalize_extension(path));
    if (it == report_writers_.end()) {
        return Result<std::unique_ptr<IReportWriter>>::err(
            IoError::unsupported_format,
            "no report writer for extension '" + path.extension().string() + "'");
    }
    return Result<std::unique_ptr<IReportWriter>>::ok(it->second());
}

}  // namespace reconstruct3d::io