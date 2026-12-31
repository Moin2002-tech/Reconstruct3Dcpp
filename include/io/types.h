//
// Reconstruct3D — I/O domain types.
//
// This header is the anti-corruption boundary between the application and the
// concrete I/O engine (Open3D / OpenCV). Everything the application exposes to
// the I/O layer lives here, as plain data, so no `open3d::` or `cv::` types
// leak into the rest of the codebase.
//
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core/types.hpp>

#include "core/types.h"

namespace reconstruct3d::io {

/// \brief Stable, machine-readable error codes for the I/O layer.
///
/// Callers (GUI status, IoService) map these to user-facing messages. The
/// enum values are deliberately scalloped to the categories in the architecture
/// document (§4.1) so error injection and translation are exhaustive.
enum class IoError {
    ok = 0,
    file_not_found,
    permission_denied,
    unsupported_format,
    corrupted_file,
    disk_full,
    write_failed,
    read_failed,
    invalid_calibration,
    invalid_input,
    export_in_progress,
    io_error
};

[[nodiscard]] inline const char* to_string(IoError error) noexcept {
    switch (error) {
        case IoError::ok: return "ok";
        case IoError::file_not_found: return "file_not_found";
        case IoError::permission_denied: return "permission_denied";
        case IoError::unsupported_format: return "unsupported_format";
        case IoError::corrupted_file: return "corrupted_file";
        case IoError::disk_full: return "disk_full";
        case IoError::write_failed: return "write_failed";
        case IoError::read_failed: return "read_failed";
        case IoError::invalid_calibration: return "invalid_calibration";
        case IoError::invalid_input: return "invalid_input";
        case IoError::export_in_progress: return "export_in_progress";
        case IoError::io_error: return "io_error";
    }
    return "unknown_error";
}

/// \brief Minimal result type replacing std::expected (C++23 is not available).
///
/// A value is either Ok with an embedded payload or Err with an IoError and an
/// optional human-readable message. This is value-oriented: it is copyable and
/// movable, never throws, and is safe to hand across thread boundaries.
template <typename T>
class Result {
public:
    Result() : error_(IoError::io_error) {}  // invalid default; use ok()/err()

    static Result ok(T value) {
        Result result;
        result.value_ = std::move(value);
        result.error_ = IoError::ok;
        return result;
    }

    static Result err(IoError error, std::string message = {}) {
        Result result;
        result.error_ = error;
        result.message_ = std::move(message);
        return result;
    }

    [[nodiscard]] bool has_value() const noexcept { return error_ == IoError::ok; }
    explicit operator bool() const noexcept { return has_value(); }

    [[nodiscard]] T& value() & { return value_; }
    [[nodiscard]] const T& value() const& { return value_; }
    [[nodiscard]] T&& value() && { return std::move(value_); }

    [[nodiscard]] const T& value_or(const T& fallback) const {
        return has_value() ? value_ : fallback;
    }

    [[nodiscard]] IoError error() const noexcept { return error_; }
    [[nodiscard]] const std::string& message() const noexcept { return message_; }

private:
    T value_{};
    IoError error_ = IoError::io_error;
    std::string message_;
};

template <>
class Result<void> {
public:
    static Result ok() {
        Result result;
        result.error_ = IoError::ok;
        return result;
    }

    static Result err(IoError error, std::string message = {}) {
        Result result;
        result.error_ = error;
        result.message_ = std::move(message);
        return result;
    }

    [[nodiscard]] bool has_value() const noexcept { return error_ == IoError::ok; }
    explicit operator bool() const noexcept { return has_value(); }

    [[nodiscard]] IoError error() const noexcept { return error_; }
    [[nodiscard]] const std::string& message() const noexcept { return message_; }

    Result() = default;

    IoError error_ = IoError::io_error;
    std::string message_;
};

// ---------------------------------------------------------------------------
// Domain export types (plain data; no Open3D/OpenCV dependencies).
// ---------------------------------------------------------------------------

/// \brief Sparse or dense point cloud destined for export.
struct PointCloudExport {
    std::vector<Eigen::Vector3d> points;
    std::optional<std::vector<Eigen::Vector3d>> normals;
    std::optional<std::vector<cv::Vec3b>> colors;  // BGR, RGB order handled by writers
};

/// \brief Triangle mesh destined for export.
struct MeshExport {
    std::vector<Eigen::Vector3d> vertices;
    std::optional<std::vector<Eigen::Vector3d>> normals;
    std::vector<std::array<int, 3>> triangles;
    std::optional<std::vector<cv::Vec3b>> vertex_colors;  // RGB
    std::optional<std::vector<cv::Vec3b>> triangle_colors; // RGB
};

/// \brief Camera trajectory destined for export.
struct TrajectoryExport {
    std::vector<TrajectorySample> samples;
};

/// \brief Structured summary of a reconstruction run.
struct ReportExport {
    uint64_t version = 0;
    double runtime_seconds = 0.0;
    int num_keyframes = 0;
    int num_points = 0;
    int num_mesh_triangles = 0;
    double reprojection_error_before = 0.0;
    double reprojection_error_after = 0.0;
    double voxel_length = 0.0;
    bool metric_unknown = false;
    std::map<std::string, std::string> errors;
};

}  // namespace reconstruct3d::io