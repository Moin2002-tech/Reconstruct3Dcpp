//
// Reconstruct3D — concrete writer/reader declarations (internal, not public API).
//
// Each writer implements the matching interface from io/iowriter.h. The
// default registry in registry_build.cpp instantiates these.
//
#pragma once

#include <memory>
#include <string>

#include "io/iowriter.h"

namespace reconstruct3d::io {

class PlyPointCloudWriter final : public IPointCloudWriter {
public:
    Result<void> write(const PointCloudExport& cloud,
                       const std::filesystem::path& path) override;
    std::string extension() const override;
};

class PlyMeshWriter final : public IMeshWriter {
public:
    Result<void> write(const MeshExport& mesh, const std::filesystem::path& path) override;
    std::string extension() const override;
};

class ObjMeshWriter final : public IMeshWriter {
public:
    Result<void> write(const MeshExport& mesh, const std::filesystem::path& path) override;
    std::string extension() const override;
};

class StlMeshWriter final : public IMeshWriter {
public:
    Result<void> write(const MeshExport& mesh, const std::filesystem::path& path) override;
    std::string extension() const override;
};

class TumTrajectoryWriter final : public ITrajectoryWriter {
public:
    Result<void> write(const TrajectoryExport& trajectory,
                       const std::filesystem::path& path) override;
    std::string extension() const override;
};

class CsvTrajectoryWriter final : public ITrajectoryWriter {
public:
    Result<void> write(const TrajectoryExport& trajectory,
                       const std::filesystem::path& path) override;
    std::string extension() const override;
};

class JsonReportWriter final : public IReportWriter {
public:
    Result<void> write(const ReportExport& report,
                       const std::filesystem::path& path) override;
    std::string extension() const override;
};

class YamlCalibrationReader final : public ICalibrationReader {
public:
    Result<::reconstruct3d::CameraModel> read(
        const std::filesystem::path& path) override;
    std::string extension() const override;
};

}  // namespace reconstruct3d::io