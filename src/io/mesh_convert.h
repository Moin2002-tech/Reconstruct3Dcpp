//
// Reconstruct3D — internal Open3D conversion helpers (not part of the public API).
//
#pragma once

#include <open3d/geometry/PointCloud.h>
#include <open3d/geometry/TriangleMesh.h>

#include <array>
#include <optional>
#include <utility>
#include <vector>

#include <opencv2/core/types.hpp>

#include "io/types.h"

namespace reconstruct3d::io {
namespace internal {

inline Eigen::Vector3d bgr_to_rgb_float(const cv::Vec3b& bgr) {
    return Eigen::Vector3d(bgr[2] / 255.0, bgr[1] / 255.0, bgr[0] / 255.0);
}

inline open3d::geometry::PointCloud to_open3d_cloud(const PointCloudExport& cloud) {
    open3d::geometry::PointCloud pcl;
    pcl.points_ = std::vector<Eigen::Vector3d>(cloud.points.begin(), cloud.points.end());

    if (cloud.normals.has_value() && cloud.normals->size() == cloud.points.size()) {
        pcl.normals_ = std::vector<Eigen::Vector3d>(*cloud.normals);
    }
    if (cloud.colors.has_value() && cloud.colors->size() == cloud.points.size()) {
        std::vector<Eigen::Vector3d> cols;
        cols.reserve(cloud.colors->size());
        for (const auto& bgr : *cloud.colors) cols.push_back(bgr_to_rgb_float(bgr));
        pcl.colors_ = std::move(cols);
    }
    return pcl;
}

inline open3d::geometry::TriangleMesh to_open3d_mesh(const MeshExport& mesh) {
    open3d::geometry::TriangleMesh tri;
    tri.vertices_ = std::vector<Eigen::Vector3d>(mesh.vertices.begin(), mesh.vertices.end());
    tri.triangles_.reserve(mesh.triangles.size());
    for (const auto& f : mesh.triangles) {
        tri.triangles_.push_back(Eigen::Vector3i(f[0], f[1], f[2]));
    }

    // Open3D 0.20 TriangleMesh exposes triangle normals (per-face); per-vertex
    // normals are computed on demand. Map them when counts match.
    if (mesh.normals.has_value() && mesh.normals->size() == mesh.triangles.size()) {
        tri.triangle_normals_ = std::vector<Eigen::Vector3d>(*mesh.normals);
    }
    return tri;
}

}  // namespace internal
}  // namespace reconstruct3d::io