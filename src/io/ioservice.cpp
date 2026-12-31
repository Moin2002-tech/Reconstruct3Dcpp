//
// Reconstruct3D — IoService implementation.
//

#include "io/ioservice.h"

#include <future>
#include <thread>
#include <utility>

#include "io/io_util.h"
#include "registry_build.h"
#include "writers.h"

namespace reconstruct3d::io {
namespace {

constexpr int kWorkerCount = 2;

struct ExportState {
    std::atomic<bool> in_progress{false};
};

}  // namespace

IoService::IoService() : main_thread_id_(std::this_thread::get_id()), registry_(build_default_registry()) {
    for (int i = 0; i < kWorkerCount; ++i) {
        workers_.emplace_back([this] { worker_loop(); });
    }
}

IoService::~IoService() { stop(); }

void IoService::stop() {
    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        stopping_ = true;
    }
    queue_cv_.notify_all();
    for (auto& t : workers_) {
        if (t.joinable() && t.get_id() != main_thread_id_) t.join();
    }
    workers_.clear();
}

bool IoService::export_in_progress() const { return export_in_progress_.load(); }

Result<::reconstruct3d::CameraModel> IoService::read_calibration(
    const std::filesystem::path& path) {
    YamlCalibrationReader reader;
    return reader.read(path);
}

std::future<Result<void>> IoService::export_point_cloud(const PointCloudExport& cloud,
                                                        const std::filesystem::path& path) {
    return submit([cloud, path, this]() -> Result<void> {
        if (export_in_progress_.exchange(true)) {
            return Result<void>::err(IoError::export_in_progress,
                                     "another export is already in progress");
        }
        struct Guard {
            std::atomic<bool>& flag;
            ~Guard() { flag.store(false); }
        } guard{export_in_progress_};

        auto writer = registry_.make_point_cloud_writer(path);
        if (!writer) return Result<void>::err(writer.error(), writer.message());
        return writer.value()->write(cloud, path);
    });
}

std::future<Result<void>> IoService::export_mesh(const MeshExport& mesh,
                                                 const std::filesystem::path& path) {
    return submit([mesh, path, this]() -> Result<void> {
        if (export_in_progress_.exchange(true)) {
            return Result<void>::err(IoError::export_in_progress,
                                     "another export is already in progress");
        }
        struct Guard {
            std::atomic<bool>& flag;
            ~Guard() { flag.store(false); }
        } guard{export_in_progress_};

        auto writer = registry_.make_mesh_writer(path);
        if (!writer) {
            return Result<void>::err(writer.error(), writer.message());
        }
        return writer.value()->write(mesh, path);
    });
}

std::future<Result<void>> IoService::export_trajectory(const TrajectoryExport& trajectory,
                                                       const std::filesystem::path& path) {
    return submit([trajectory, path, this]() -> Result<void> {
        if (export_in_progress_.exchange(true)) {
            return Result<void>::err(IoError::export_in_progress,
                                     "another export is already in progress");
        }
        struct Guard {
            std::atomic<bool>& flag;
            ~Guard() { flag.store(false); }
        } guard{export_in_progress_};

        auto writer = registry_.make_trajectory_writer(path);
        if (!writer) return Result<void>::err(writer.error(), writer.message());
        return writer.value()->write(trajectory, path);
    });
}

std::future<Result<void>> IoService::export_report(const ReportExport& report,
                                                   const std::filesystem::path& path) {
    return submit([report, path, this]() -> Result<void> {
        if (export_in_progress_.exchange(true)) {
            return Result<void>::err(IoError::export_in_progress,
                                     "another export is already in progress");
        }
        struct Guard {
            std::atomic<bool>& flag;
            ~Guard() { flag.store(false); }
        } guard{export_in_progress_};

        auto writer = registry_.make_report_writer(path);
        if (!writer) return Result<void>::err(writer.error(), writer.message());
        return writer.value()->write(report, path);
    });
}

std::future<Result<void>> IoService::submit(std::function<Result<void>()> fn) {
    auto task = std::make_shared<std::packaged_task<Result<void>()>>(std::move(fn));
    auto future = task->get_future();

    {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (stopping_) {
            auto p = std::make_shared<std::promise<Result<void>>>();
            auto f = p->get_future();
            p->set_value(Result<void>::err(IoError::io_error, "IoService is stopping"));
            return f;
        }
        queue_.push_back(Task{std::move(task)});
    }
    queue_cv_.notify_one();
    return future;
}

void IoService::worker_loop() {
    while (true) {
        std::optional<Task> task;
        {
            std::unique_lock<std::mutex> lock(queue_mutex_);
            queue_cv_.wait(lock, [this] { return stopping_ || !queue_.empty(); });
            if (queue_.empty()) {
                if (stopping_) return;
                continue;
            }
            task = std::move(queue_.front());
            queue_.erase(queue_.begin());
        }
        if (task) {
            // Invoking the packaged_task stores its return value (a Result<void>)
            // into the associated future; exceptions are captured by the future.
            try {
                (void)(*task->task)();
            } catch (...) {
                // packaged_task captures exceptions into the future; this is
                // unreachable in normal operation but keeps the worker alive.
            }
        }
    }
}

}  // namespace reconstruct3d::io