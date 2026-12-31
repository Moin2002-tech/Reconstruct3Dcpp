//
// Reconstruct3D — JSON report writer (nlohmann/json), implementation.
//
#include <nlohmann/json.hpp>

#include <string>

#include "io/io_util.h"
#include "writers.h"

namespace reconstruct3d::io {
namespace {

std::string build_json(const ReportExport& report) {
    nlohmann::json j;
    j["version"] = report.version;
    j["runtime_seconds"] = report.runtime_seconds;
    j["num_keyframes"] = report.num_keyframes;
    j["num_points"] = report.num_points;
    j["num_mesh_triangles"] = report.num_mesh_triangles;
    j["reprojection_error_before"] = report.reprojection_error_before;
    j["reprojection_error_after"] = report.reprojection_error_after;
    j["voxel_length"] = report.voxel_length;
    j["metric_unknown"] = report.metric_unknown;
    j["errors"] = report.errors;
    return j.dump(2);
}

}  // namespace

Result<void> JsonReportWriter::write(const ReportExport& report,
                                    const std::filesystem::path& path) {
    return atomic_write(path, build_json(report));
}

std::string JsonReportWriter::extension() const { return ".json"; }

}  // namespace reconstruct3d::io