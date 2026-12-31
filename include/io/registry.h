//
// Reconstruct3D — WriterRegistry.
//
// Maps a file extension to a factory that constructs the appropriate writer.
// Adding a new format requires registering one factory; no writer or service
// code changes. The registry is built once and is read-only afterwards, so it
// is safe to share across threads.
//
#pragma once

#include <functional>
#include <memory>
#include <string>
#include <unordered_map>

#include "io/iowriter.h"

namespace reconstruct3d::io {

using PointCloudWriterFactory =
    std::function<std::unique_ptr<IPointCloudWriter>()>;
using MeshWriterFactory = std::function<std::unique_ptr<IMeshWriter>()>;
using TrajectoryWriterFactory =
    std::function<std::unique_ptr<ITrajectoryWriter>()>;
using ReportWriterFactory = std::function<std::unique_ptr<IReportWriter>()>;

/// \brief Extension-keyed factory tables for each writer kind.
class WriterRegistry {
public:
    WriterRegistry() = default;

    /// \brief Register a point-cloud writer for its extension.
    void register_point_cloud_writer(std::string extension,
                                    PointCloudWriterFactory factory);

    /// \brief Register a mesh writer for its extension.
    void register_mesh_writer(std::string extension, MeshWriterFactory factory);

    /// \brief Register a trajectory writer for its extension.
    void register_trajectory_writer(std::string extension,
                                   TrajectoryWriterFactory factory);

    /// \brief Register a report writer for its extension.
    void register_report_writer(std::string extension, ReportWriterFactory factory);

    /// \brief Get a point-cloud writer for @p path. Err on unknown extension.
    Result<std::unique_ptr<IPointCloudWriter>>
    make_point_cloud_writer(const std::filesystem::path& path) const;

    /// \brief Get a mesh writer for @p path. Err on unknown extension.
    Result<std::unique_ptr<IMeshWriter>> make_mesh_writer(
        const std::filesystem::path& path) const;

    /// \brief Get a trajectory writer for @p path. Err on unknown extension.
    Result<std::unique_ptr<ITrajectoryWriter>> make_trajectory_writer(
        const std::filesystem::path& path) const;

    /// \brief Get a report writer for @p path. Err on unknown extension.
    Result<std::unique_ptr<IReportWriter>> make_report_writer(
        const std::filesystem::path& path) const;

private:
    static std::string normalize_extension(const std::filesystem::path& path);

    std::unordered_map<std::string, PointCloudWriterFactory> point_cloud_writers_;
    std::unordered_map<std::string, MeshWriterFactory> mesh_writers_;
    std::unordered_map<std::string, TrajectoryWriterFactory> trajectory_writers_;
    std::unordered_map<std::string, ReportWriterFactory> report_writers_;
};

}  // namespace reconstruct3d::io