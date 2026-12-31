//
// Reconstruct3D — default writer registrations implementation.
//

#include "registry_build.h"

#include "writers.h"

namespace reconstruct3d::io {

WriterRegistry build_default_registry() {
    WriterRegistry registry;

    // Point clouds
    registry.register_point_cloud_writer(".ply", [] {
        return std::make_unique<PlyPointCloudWriter>();
    });

    // Meshes
    registry.register_mesh_writer(".ply", [] { return std::make_unique<PlyMeshWriter>(); });
    registry.register_mesh_writer(".obj", [] { return std::make_unique<ObjMeshWriter>(); });
    registry.register_mesh_writer(".stl", [] { return std::make_unique<StlMeshWriter>(); });

    // Trajectories
    registry.register_trajectory_writer(".tum", [] {
        return std::make_unique<TumTrajectoryWriter>();
    });
    registry.register_trajectory_writer(".csv", [] {
        return std::make_unique<CsvTrajectoryWriter>();
    });

    // Reports
    registry.register_report_writer(".json", [] { return std::make_unique<JsonReportWriter>(); });

    return registry;
}

}  // namespace reconstruct3d::io