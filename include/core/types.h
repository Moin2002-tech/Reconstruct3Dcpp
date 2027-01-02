//
// Created by moinshaikh on 12/26/26.
//
#pragma once
#ifndef RECONSTRUCT3D_TYPES_H
#define RECONSTRUCT3D_TYPES_H

#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core/mat.hpp>
#include <opencv2/videoio.hpp>

#include <open3d/geometry/PointCloud.h>
#include <open3d/geometry/TriangleMesh.h>

namespace reconstruct3d {

  inline constexpr std::array<std::string, 7> ImageExtension{".jpg", ".jpeg",".png", ".bmp", ".tif", ".tiff", ".webp"};
    inline constexpr  std::array<std::string,6> VideoExtension{".mp4", ".mov", ".avi", ".mkv", ".m4v", ".webm"};
/**
 * @brief Camera intrinsics, distortion model and (optional) undistortion maps.
 *
 * A single representation is used throughout the pipeline: when @ref undistorted
 * is true, @ref K and @ref image_size describe the rectified camera and
 * @ref map_x / @ref map_y hold the remap tables produced by
 * cv::initUndistortRectifyMap. Mixing distorted and undistorted intrinsics
 * between tracking, COLMAP and dense fusion is a common source of bugs, so the
 * flag makes the chosen representation explicit.
 */
struct CameraModel {
    Eigen::Matrix3d K = Eigen::Matrix3d::Identity(); ///< 3x3 intrinsic matrix.
    cv::Mat distortion;                              ///< OpenCV distortion coefficients.
    cv::Size image_size{0, 0};                       ///< Image width/height in pixels.
    std::string model_name = "PINHOLE";              ///< Camera model name (PINHOLE, SIMPLE_PINHOLE, ...).
    double reprojection_rms = 0.0;                   ///< RMS reprojection error from calibration.
    bool undistorted = true;                         ///< True if K is the rectified intrinsics.
    cv::Mat map_x, map_y;                            ///< Undistortion maps (valid when undistorted).
    cv::Mat valid_mask;                              ///< Valid pixels after undistortion.
};

/**
 * @brief A single captured frame produced by the capture thread.
 *
 * Frames are pushed into a bounded queue; a live source drops the oldest frame
 * when tracking falls behind. @ref rect optionally carries a region of interest.
 */
struct Frame {
    int64_t ids = 0;          ///< Monotonic frame id.
    double timestamp = 0.0;   ///< Frame timestamp (seconds).
    cv::Mat frame;            ///< Image data (BGR, as captured).
    cv::Rect rect;            ///< Optional region of interest.
    bool valid = true;        ///< False if the frame could not be read.
};

/**
 * @brief One observation of a 3D map point in a keyframe.
 *
 * Stores the measured pixel and an optional depth, so that reprojection
 * residuals can be computed during bundle adjustment.
 */
struct Observation {
    int keyframe_id = -1;             ///< Index of the observing keyframe.
    cv::Point2f pixel{0.f, 0.f};      ///< Measured pixel (u, v).
    std::optional<double> depth;      ///< Optional depth (meters) if available.
    bool valid = true;                ///< False if the observation is an outlier.
};

/**
 * @brief A keyframe: a frame promoted to the map with a camera pose.
 *
 * Holds the features detected in the frame and the list of map points it
 * observes. Only the tracker creates keyframes; bundle adjustment refines
 * @ref T_wc in place on a copy of the keyframe window.
 */
struct Keyframe {
    int id = -1;                                          ///< Keyframe id.
    Eigen::Matrix4d T_wc = Eigen::Matrix4d::Identity();   ///< Camera pose in world coordinates (4x4).
    std::vector<cv::KeyPoint> keypoints;                  ///< Detected keypoints.
    cv::Mat descriptors;                                  ///< Feature descriptors.
    std::vector<int> point_ids;                           ///< Map point ids observed (convenience).
    std::vector<Observation> observations;                ///< Per-point observations in this keyframe.
    double timestamp = 0.0;                               ///< Keyframe timestamp.
};

/**
 * @brief Scale reference used to fix the (otherwise unknown) metric scale.
 *
 * A single camera recovers shape up to scale. A checkerboard with a known
 * square size (or any object of known dimension) supplies the reference; the
 * scale factor is estimated with Umeyama/Procrustes. If no reference exists,
 * @ref has_reference stays false and the reconstruction is reported as
 * metric-unknown rather than silently assuming units.
 */
struct ScaleReference {
    bool has_reference = false;  ///< True if a metric reference was used.
    double scale = 1.0;          ///< Metric scale applied to points/mesh/trajectory.
    std::string method;          ///< "checkerboard", "known_object" or "none".
    std::string notes;           ///< Free-form notes about the reference.
};

/**
 * @brief A 3D point in the sparse map.
 *
 * Stores its world position, color and the observations that see it. The
 * observation list is required for bundle adjustment and residual computation;
 * @ref num_observations is a cached count for quick filtering.
 */
struct MapPoint {
    int id = -1;                              ///< Map point id.
    Eigen::Vector3d position = Eigen::Vector3d::Zero(); ///< World position (x, y, z).
    cv::Vec3b color{0, 0, 0};                 ///< RGB color.
    std::vector<Observation> observations;     ///< Observations of this point.
    int num_observations = 0;                 ///< Cached observation count.
    bool valid = true;                        ///< False if the point was removed.
};

/**
 * @brief The mutable map store shared between tracker and backend.
 *
 * Only the tracker (new keyframes/points) and bundle adjustment (refined
 * poses/points) write to a Map, and always under @ref mutex. Readers obtain an
 * immutable @ref Snapshot instead of locking. @ref version is bumped on every
 * write so stale backend results can be discarded.
 */
struct Map {
    std::vector<Keyframe> keyframes;   ///< All keyframes in the map.
    std::vector<MapPoint> points;      ///< All map points.
    CameraModel camera;                ///< Calibration used for this map.
    ScaleReference scale;              ///< Metric scale reference.
    uint64_t version = 0;             ///< Monotonic version, bumped on write.
    std::mutex mutex;                 ///< Guards all fields above.
};

/**
 * @brief Immutable copy of a Map handed to readers (GUI, dense, output).
 *
 * Readers hold a shared_ptr<const Snapshot> and never take the writer mutex
 * after the copy, so drawing and dense fusion never block tracking.
 */
struct Snapshot {
    uint64_t version = 0;              ///< Version of the source Map at copy time.
    std::vector<Keyframe> keyframes;   ///< Copy of keyframes.
    std::vector<MapPoint> points;      ///< Copy of map points.
    CameraModel camera;                ///< Copy of calibration.
    ScaleReference scale;              ///< Copy of scale reference.
};

/**
 * @brief Capture source handle (video file or webcam).
 */
struct MediaType {
    cv::VideoCapture capture;    ///< OpenCV capture (FFmpeg for files, V4L2 for cameras).
    cv::VideoWriter video_writer; ///< Optional video writer.
};

/**
 * @brief Feature detector/descriptor choice.
 */
enum class FeatureType { SIFT, ORB };

/**
 * @brief Runtime configuration for a reconstruction run.
 */
struct Config {
    std::string video_path;        ///< Input video file (empty for webcam).
    std::string calibration_path;  ///< Path to camera_params.yml.
    std::string output_dir;        ///< Output directory for PLY/OBJ/TUM/report.
    FeatureType feature_type = FeatureType::SIFT; ///< Detector to use.
    int keyframe_min_rotation_deg = 5;            ///< Min rotation to create a keyframe.
    int keyframe_min_translation = 10;           ///< Min translation (px) to create a keyframe.
    double keyframe_min_parallax = 0.5;          ///< Min parallax (deg) to create a keyframe.
    int ba_window_size = 10;                     ///< Keyframes in the BA window.
    bool run_dense = true;                       ///< Run dense fusion + mesh.
    int dense_voxel_resolution = 128;            ///< TSDF grid resolution.
    double dense_voxel_length = 0.05;            ///< TSDF voxel size (meters).
    double dense_sdf_trunc = 0.1;                ///< TSDF truncation (meters).
    bool metric_unknown = false;                 ///< True if no scale reference exists.
};

/**
 * @brief One sample of the recovered camera trajectory.
 */
struct TrajectorySample {
    double timestamp = 0.0;                       ///< Timestamp.
    Eigen::Vector3d t = Eigen::Vector3d::Zero();  ///< Translation (world).
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity(); ///< Rotation (world).
};

/**
 * @brief Final reconstruction result and report data.
 */
struct ReconstructionResult {
    std::shared_ptr<open3d::geometry::PointCloud> sparse_cloud;   ///< Sparse point cloud.
    std::shared_ptr<open3d::geometry::TriangleMesh> mesh;         ///< Dense mesh.
    std::vector<TrajectorySample> trajectory;                     ///< Camera path.
    double reprojection_error_before = 0.0;                      ///< Mean reprojection error before BA.
    double reprojection_error_after = 0.0;                        ///< Mean reprojection error after BA.
    int num_keyframes = 0;                                       ///< Number of keyframes.
    int num_points = 0;                                          ///< Number of map points.
    int num_mesh_triangles = 0;                                   ///< Number of mesh triangles.
    double runtime_seconds = 0.0;                                 ///< Total runtime.
    std::string report_json;                                     ///< Serialized report.
};

} // namespace reconstruct3d

#endif // RECONSTRUCT3D_TYPES_H