//
// Reconstruct3D — I/O utilities implementation.
//

#include "io/io_util.h"

#include <cerrno>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <system_error>

#include <io/process_compat.h>

namespace reconstruct3d::io {
namespace {

std::filesystem::path temp_path_for(const std::filesystem::path& target,
                                   const std::filesystem::path& tmp_dir) {
    std::error_code ec;
    std::filesystem::path dir = tmp_dir.empty() ? target.parent_path() : tmp_dir;
    if (dir.empty()) dir = ".";
    // Unique-ish suffix per process; collisions with the same pid are not
    // possible in a single writer, and the rename is atomic regardless.
    return dir / (target.filename().string() + ".tmp." + std::to_string(current_process_id()));
}

}  // namespace

std::string normalized_extension(const std::filesystem::path& path) {
    std::string ext = path.extension().string();
    for (char& c : ext) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    if (ext.empty()) return ext;
    if (ext.front() != '.') ext.insert(ext.begin(), '.');
    return ext;
}

Result<void> ensure_directory_writable(const std::filesystem::path& dir) {
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    if (ec && !std::filesystem::exists(dir)) {
        return Result<void>::err(IoError::io_error,
                                 "cannot create directory '" + dir.string() + "': " + ec.message());
    }
    if (!std::filesystem::exists(dir)) {
        return Result<void>::err(IoError::file_not_found,
                                 "directory does not exist: " + dir.string());
    }
    if (!std::filesystem::is_directory(dir)) {
        return Result<void>::err(IoError::io_error,
                                 "not a directory: " + dir.string());
    }
    // Probe writability by creating and removing a temp file.
    std::filesystem::path probe = dir / (".rw_probe_" + std::to_string(current_process_id()));
    {
        std::ofstream out(probe, std::ios::trunc);
        if (!out) {
            return Result<void>::err(IoError::permission_denied,
                                     "directory is not writable: " + dir.string());
        }
        out << "ok";
        out.close();
    }
    std::filesystem::remove(probe, ec);
    return Result<void>::ok();
}

Result<void> atomic_write(const std::filesystem::path& path,
                          const std::string& content,
                          const std::filesystem::path& tmp_dir) {
    const std::filesystem::path tmp = temp_path_for(path, tmp_dir);

    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        if (!out) {
            std::error_code ec;
            std::filesystem::remove(tmp, ec);
            const auto err = errno;
            const IoError code = (err == ENOSPC) ? IoError::disk_full
                              : (err == EACCES || err == EPERM)
                                    ? IoError::permission_denied
                                    : IoError::write_failed;
            return Result<void>::err(code,
                                     "cannot open temp file '" + tmp.string() + "': " +
                                         std::strerror(err));
        }
        out.write(content.data(), static_cast<std::streamsize>(content.size()));
        out.flush();
        if (!out) {
            std::error_code ec;
            std::filesystem::remove(tmp, ec);
            return Result<void>::err(IoError::disk_full,
                                     "write to temp file failed: " + tmp.string());
        }
    }

    std::error_code ec;
    std::filesystem::rename(tmp, path, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        const IoError code = (ec.value() == ENOSPC) ? IoError::disk_full : IoError::write_failed;
        return Result<void>::err(code,
                                 "cannot finalize '" + path.string() + "': " + ec.message());
    }
    return Result<void>::ok();
}

std::uint64_t estimate_mesh_bytes(const MeshExport& mesh) {
    // Rough upper bound: vertices (~32B), normals (~32B), colors (~3B), faces
    // (~24B for three indices). Buffered/ASCII writers may be larger; this is a
    // disk-space pre-flight estimate, not a precise size.
    std::uint64_t bytes = mesh.vertices.size() * (32 + 32 + 3);
    bytes += mesh.triangles.size() * 24;
    return bytes;
}

Result<void> fail(IoError error, const std::string& context) {
    return Result<void>::err(error, context);
}

}  // namespace reconstruct3d::io