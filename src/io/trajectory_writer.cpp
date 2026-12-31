//
// Reconstruct3D — TUM and CSV trajectory writers, implementation.
//
// Plain-text writers; no Open3D dependency. TUM is the canonical SLAM format
// ("timestamp tx ty tz qx qy qz qw") and is evo-compatible. CSV emits the same
// columns with a header row.
//
#include <cstdio>
#include <string>

#include "io/io_util.h"
#include "writers.h"

namespace reconstruct3d::io {
namespace {

Result<void> write_text(const std::filesystem::path& path, const std::string& content) {
    auto pre = ensure_directory_writable(path.parent_path());
    if (!pre) return pre;
    return atomic_write(path, content);
}

std::string format_trajectory(const TrajectoryExport& trajectory, bool with_header) {
    std::string out;
    if (with_header) out += "# timestamp tx ty tz qx qy qz qw\n";
    char buf[256];
    for (const auto& s : trajectory.samples) {
        std::snprintf(buf, sizeof(buf), "%.6f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n",
                      s.timestamp, s.t.x(), s.t.y(), s.t.z(),
                      s.q.x(), s.q.y(), s.q.z(), s.q.w());
        out += buf;
    }
    return out;
}

}  // namespace

Result<void> TumTrajectoryWriter::write(const TrajectoryExport& trajectory,
                                       const std::filesystem::path& path) {
    return write_text(path, format_trajectory(trajectory, /*with_header=*/false));
}

std::string TumTrajectoryWriter::extension() const { return ".tum"; }

Result<void> CsvTrajectoryWriter::write(const TrajectoryExport& trajectory,
                                        const std::filesystem::path& path) {
    return write_text(path, format_trajectory(trajectory, /*with_header=*/true));
}

std::string CsvTrajectoryWriter::extension() const { return ".csv"; }

}  // namespace reconstruct3d::io