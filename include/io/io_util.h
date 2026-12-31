//
// Reconstruct3D — I/O utilities.
//
// Shared helpers for pre-flight validation, atomic writes, and mapping
// underlying OS/OpenCV/Open3D failures to IoError.
//
#pragma once

#include <cstdint>
#include <filesystem>
#include <string>

#include "io/types.h"

namespace reconstruct3d::io {

/// \brief Lower-case file extension including the leading dot (".ply").
std::string normalized_extension(const std::filesystem::path& path);

/// \brief Ensure @p dir exists and is writable, creating it if needed.
/// \return ok, or permission_denied / io_error with a message.
Result<void> ensure_directory_writable(const std::filesystem::path& dir);

/// \brief Write @p content to @p path atomically.
///
/// Writes to "<path>.tmp.<pid>", flushes, then renames over the target on the
/// same filesystem. On any failure the temporary file is removed and an IoError
/// is returned; the destination is never left partially written.
Result<void> atomic_write(const std::filesystem::path& path,
                          const std::string& content,
                          const std::filesystem::path& tmp_dir = {});

/// \brief Estimate the serialized size (bytes) of a triangle mesh.
std::uint64_t estimate_mesh_bytes(const MeshExport& mesh);

/// \brief Map a generic failure to IoError, preserving context in the message.
Result<void> fail(IoError error, const std::string& context);

/// \brief Write a string buffer to a file atomically (tmp + rename).
///
/// Shared by text writers and Open3D wrappers that need to publish a file.
Result<void> write_string_atomic(const std::filesystem::path& path,
                                const std::string& content);

}  // namespace reconstruct3d::io