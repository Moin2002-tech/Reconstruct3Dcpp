//
// Reconstruct3D — IoService (asynchronous export orchestrator).
//
// Owns a WriterRegistry and a fixed-size worker thread pool. Exports are
// submitted from the GUI/CLI and executed off the caller thread, with
// pre-flight validation and atomic publication. Only one export runs at a
// time (export_in_progress guard); concurrent submissions are rejected.
//
#pragma once

#include <atomic>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "io/registry.h"
#include "io/types.h"

namespace reconstruct3d::io {

/// \brief Asynchronous I/O service for exporting reconstructions.
///
/// Usage:
///   IoService service;
///   auto fut = service.export_mesh(mesh, out_dir / "mesh.ply");
///   auto res = fut.get();  // blocks until done; returns IoError + message
///
/// The service must be shut down (destructor or stop()) to join workers.
class IoService {
public:
    IoService();
    ~IoService();

    IoService(const IoService&) = delete;
    IoService& operator=(const IoService&) = delete;

    /// \brief Request a graceful stop; workers finish the current task then exit.
    void stop();

    /// \brief Export a point cloud to @p path. Rejects if an export is in flight.
    std::future<Result<void>> export_point_cloud(const PointCloudExport& cloud,
                                                const std::filesystem::path& path);

    /// \brief Export a mesh to @p path.
    std::future<Result<void>> export_mesh(const MeshExport& mesh,
                                          const std::filesystem::path& path);

    /// \brief Export a trajectory to @p path (.tum or .csv).
    std::future<Result<void>> export_trajectory(const TrajectoryExport& trajectory,
                                                const std::filesystem::path& path);

    /// \brief Export a report to @p path (.json).
    std::future<Result<void>> export_report(const ReportExport& report,
                                           const std::filesystem::path& path);

    /// \brief True if an export is currently running (or queued).
    [[nodiscard]] bool export_in_progress() const;

    /// \brief Read a calibration file into a CameraModel (blocking, fast I/O).
    Result<::reconstruct3d::CameraModel> read_calibration(
        const std::filesystem::path& path);

private:
    struct Task {
        std::shared_ptr<std::packaged_task<Result<void>()>> task;
    };

    void worker_loop();
    std::future<Result<void>> submit(std::function<Result<void>()> fn);

    std::thread::id main_thread_id_;

    WriterRegistry registry_;
    std::vector<std::thread> workers_;
    std::vector<Task> queue_;
    std::mutex queue_mutex_;
    std::condition_variable queue_cv_;
    bool stopping_ = false;

    std::atomic<bool> export_in_progress_{false};
    std::atomic<std::uint64_t> active_exports_{0};
};

}  // namespace reconstruct3d::io