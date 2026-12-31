//
// Reconstruct3D — PLY writers (Open3D-backed), implementation.
//

#include <open3d/geometry/PointCloud.h>
#include <open3d/geometry/TriangleMesh.h>
#include <open3d/io/PointCloudIO.h>
#include <open3d/io/TriangleMeshIO.h>

#include <string>
#include <system_error>
#include <unistd.h>

#include "io/io_util.h"
#include "writers.h"
#include "mesh_convert.h"

namespace reconstruct3d::io {
namespace {

std::string tmp_name(const std::filesystem::path& path) {
    // Preserve the real extension so Open3D's format dispatch works on the
    // temp file (it keys off the extension, not the directory).
    std::string name = path.stem().string() + ".tmp." + std::to_string(::getpid()) +
                       path.extension().string();
    return (path.parent_path() / name).string();
}

Result<void> publish(const std::string& tmp, const std::filesystem::path& path,
                     IoError on_rename_fail, const char* what) {
    std::error_code ec;
    std::filesystem::rename(tmp, path, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return Result<void>::err(on_rename_fail, std::string(what) + ": " + ec.message());
    }
    return Result<void>::ok();
}

}  // namespace

Result<void> PlyPointCloudWriter::write(const PointCloudExport& cloud,
                                       const std::filesystem::path& path) {
    auto pre = ensure_directory_writable(path.parent_path());
    if (!pre) return pre;

    const std::string tmp = tmp_name(path);
    try {
        if (!open3d::io::WritePointCloud(tmp, internal::to_open3d_cloud(cloud))) {
            std::error_code ec;
            std::filesystem::remove(tmp, ec);
            return Result<void>::err(IoError::write_failed,
                                     "Open3D failed to write PLY: " + path.string());
        }
        return publish(tmp, path, IoError::write_failed, "cannot rename PLY into place");
    } catch (const std::exception& e) {
        std::error_code ec;
        std::filesystem::remove(tmp, ec);
        return Result<void>::err(IoError::corrupted_file, e.what());
    }
}

std::string PlyPointCloudWriter::extension() const { return ".ply"; }

Result<void> PlyMeshWriter::write(const MeshExport& mesh,
                                 const std::filesystem::path& path) {
    auto pre = ensure_directory_writable(path.parent_path());
    if (!pre) return pre;

    const std::string tmp = tmp_name(path);
    try {
        if (!open3d::io::WriteTriangleMesh(tmp, internal::to_open3d_mesh(mesh),
                                           /*write_ascii=*/false)) {
            std::error_code ec;
            std::filesystem::remove(tmp, ec);
            return Result<void>::err(IoError::write_failed,
                                     "Open3D failed to write PLY mesh: " + path.string());
        }
        return publish(tmp, path, IoError::write_failed, "cannot rename PLY mesh into place");
    } catch (const std::exception& e) {
        std::error_code ec;
        std::filesystem::remove(tmp, ec);
        return Result<void>::err(IoError::corrupted_file, e.what());
    }
}

std::string PlyMeshWriter::extension() const { return ".ply"; }

}  // namespace reconstruct3d::io