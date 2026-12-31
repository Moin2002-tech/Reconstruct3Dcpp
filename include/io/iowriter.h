//
// Reconstruct3D — I/O writer and reader interfaces.
//
// Abstract interfaces for each artifact kind. Concrete implementations live in
// src/io/ and are wired through WriterRegistry. The application and IoService
// only depend on these interfaces, never on concrete Open3D/OpenCV types.
//
#pragma once

#include <filesystem>
#include <memory>
#include <string>

#include "core/types.h"
#include "io/types.h"

namespace reconstruct3d::io {

/// \brief Writes a point cloud to a file in a specific format.
class IPointCloudWriter {
public:
    virtual ~IPointCloudWriter() = default;

    /// \brief Write @p cloud to @p path. Returns an IoError on failure.
    virtual Result<void> write(const PointCloudExport& cloud,
                              const std::filesystem::path& path) = 0;

    /// \brief File extension this writer handles, including the dot (".ply").
    virtual std::string extension() const = 0;
};

/// \brief Writes a triangle mesh to a file in a specific format.
class IMeshWriter {
public:
    virtual ~IMeshWriter() = default;

    virtual Result<void> write(const MeshExport& mesh,
                              const std::filesystem::path& path) = 0;

    virtual std::string extension() const = 0;
};

/// \brief Writes a camera trajectory to a file in a specific format.
class ITrajectoryWriter {
public:
    virtual ~ITrajectoryWriter() = default;

    virtual Result<void> write(const TrajectoryExport& trajectory,
                              const std::filesystem::path& path) = 0;

    virtual std::string extension() const = 0;
};

/// \brief Writes a structured reconstruction report to a file.
class IReportWriter {
public:
    virtual ~IReportWriter() = default;

    virtual Result<void> write(const ReportExport& report,
                              const std::filesystem::path& path) = 0;

    virtual std::string extension() const = 0;
};

/// \brief Reads camera calibration from a file into a CameraModel.
class ICalibrationReader {
public:
    virtual ~ICalibrationReader() = default;

    /// \brief Read a calibration file. Returns invalid_calibration on bad data.
    virtual Result<::reconstruct3d::CameraModel> read(
        const std::filesystem::path& path) = 0;

    virtual std::string extension() const = 0;
};

}  // namespace reconstruct3d::io