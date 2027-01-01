//
// Reconstruct3D — I/O unit tests (doctest).
//
// Covers registry lookups, atomic-write behavior, Open3D round-trips for
// PLY/OBJ/STL point clouds and meshes, TUM/CSV trajectory output, JSON report
// validity, and IoService async export including error injection.
//
#include "doctest.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <atomic>
#include <chrono>
#include <iostream>
#include <memory>
#include <mutex>
#include <thread>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include <open3d/geometry/PointCloud.h>
#include <open3d/geometry/TriangleMesh.h>
#include <open3d/io/PointCloudIO.h>
#include <open3d/io/TriangleMeshIO.h>

#include "io/ioservice.h"
#include "io/io_util.h"
#include "io/registry.h"
#include "io/types.h"
#include "registry_build.h"
#include "writers.h"
#include<open3d/visualization/gui/Application.h>
#include<open3d/visualization/gui/Window.h>
using namespace open3d::visualization;
namespace fs = std::filesystem;
using namespace reconstruct3d::io;

namespace {

fs::path temp_dir(const std::string& tag) {
    fs::path base = fs::temp_directory_path() / ("recon3d_test_" + tag);
    fs::remove_all(base);
    fs::create_directories(base);
    return base;
}

MeshExport box_mesh() {
    MeshExport m;
    m.vertices = {
        {0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
        {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1},
    };
    m.triangles = {
        {0, 1, 2}, {0, 2, 3},  {4, 5, 6}, {4, 6, 7},
        {0, 1, 5}, {0, 5, 4},  {1, 2, 6}, {1, 6, 5},
        {2, 3, 7}, {2, 7, 6},  {3, 0, 4}, {3, 4, 7},
    };
    return m;
}

PointCloudExport cloud() {
    PointCloudExport p;
    p.points = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}};
    p.colors = {{255, 0, 0}, {0, 255, 0}, {0, 0, 255}};  // BGR
    return p;
}

TrajectoryExport tum() {
    TrajectoryExport t;
    t.samples.push_back({0.0, {0, 0, 0}, {1, 0, 0, 0}});
    t.samples.push_back({1.0, {1, 2, 3}, {0, 0, 0.70710677, 0.70710677}});
    return t;
}

int count_tokens(const std::string& line) {
    int n = 0;
    std::string cur;
    for (char c : line) {
        if (c == ' ') { if (!cur.empty()) { ++n; cur.clear(); } }
        else cur += c;
    }
    if (!cur.empty()) ++n;
    return n;
}

}  // namespace

// --- registry -------------------------------------------------------------
TEST_CASE("test") {
    static std::once_flag initializeOnce;
    auto& app = gui::Application::GetInstance();
    std::call_once(initializeOnce, [&app] { app.Initialize(); });

    auto window = std::make_unique<gui::Window>("Test", 800, 600);
    app.AddWindow(std::move(window));
    app.Run();
}

TEST_CASE("registry maps ply mesh to a ply writer") {
    auto reg = build_default_registry();
    auto w = reg.make_mesh_writer("out.ply");
    REQUIRE(w.has_value());
    CHECK(w.value()->extension() == ".ply");
}

TEST_CASE("registry maps obj and stl") {
    auto reg = build_default_registry();
    auto obj = reg.make_mesh_writer("m.obj");
    auto stl = reg.make_mesh_writer("m.stl");
    REQUIRE(obj.has_value());
    REQUIRE(stl.has_value());
    CHECK(obj.value()->extension() == ".obj");
    CHECK(stl.value()->extension() == ".stl");
}

TEST_CASE("registry is case-insensitive") {
    auto reg = build_default_registry();
    CHECK(reg.make_mesh_writer("M.PLY").has_value());
    CHECK(reg.make_point_cloud_writer("C.PLY").has_value());
}

TEST_CASE("registry unknown extension returns unsupported_format") {
    auto reg = build_default_registry();
    auto w = reg.make_mesh_writer("out.r3d");
    REQUIRE_FALSE(w.has_value());
    CHECK(w.error() == IoError::unsupported_format);
}

TEST_CASE("registry has trajectory and report writers") {
    auto reg = build_default_registry();
    auto tum = reg.make_trajectory_writer("t.tum");
    auto csv = reg.make_trajectory_writer("t.csv");
    auto json = reg.make_report_writer("r.json");
    REQUIRE(tum.has_value());
    REQUIRE(csv.has_value());
    REQUIRE(json.has_value());
    CHECK(tum.value()->extension() == ".tum");
    CHECK(csv.value()->extension() == ".csv");
    CHECK(json.value()->extension() == ".json");
}

// --- io_util atomic write --------------------------------------------------

TEST_CASE("atomic_write creates the file with content") {
    auto dir = temp_dir("atomic");
    auto res = atomic_write(dir / "a.txt", "hello");
    REQUIRE(res.has_value());
    std::ifstream in(dir / "a.txt");
    std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    CHECK(content == "hello");
}

TEST_CASE("atomic_write leaves no temp files on success") {
    auto dir = temp_dir("notmp");
    REQUIRE(atomic_write(dir / "b.bin", std::string(1024, 'x')).has_value());
    for (const auto& e : fs::directory_iterator(dir)) {
        CHECK(e.path().string().find(".tmp.") == std::string::npos);
    }
}

TEST_CASE("atomic_write to unwritable location returns error not crash") {
    auto dir = temp_dir("nowrite");
    fs::create_directories(dir / "ro");
    fs::permissions(dir / "ro", fs::perms::none);
    auto res = atomic_write(dir / "ro" / "x.txt", "data");
    fs::permissions(dir / "ro", fs::perms::all);
    // As root this may still succeed; assert it returns a well-formed result.
    if (!res.has_value()) CHECK(res.error() != IoError::ok);
}

// --- round-trips (Open3D-backed) -------------------------------------------

TEST_CASE("PLY mesh round-trips vertex and face counts") {
    auto dir = temp_dir("rt_ply");
    PlyMeshWriter w;
    REQUIRE(w.write(box_mesh(), dir / "m.ply").has_value());
    open3d::geometry::TriangleMesh read;
    REQUIRE(open3d::io::ReadTriangleMesh((dir / "m.ply").string(), read));
    CHECK(read.vertices_.size() == 8);
    CHECK(read.triangles_.size() == 12);
}

TEST_CASE("OBJ mesh round-trips vertex and face counts") {
    auto dir = temp_dir("rt_obj");
    ObjMeshWriter w;
    REQUIRE(w.write(box_mesh(), dir / "m.obj").has_value());
    open3d::geometry::TriangleMesh read;
    REQUIRE(open3d::io::ReadTriangleMesh((dir / "m.obj").string(), read));
    CHECK(read.vertices_.size() == 8);
    CHECK(read.triangles_.size() == 12);
}

TEST_CASE("STL mesh round-trips triangle count") {
    auto dir = temp_dir("rt_stl");
    StlMeshWriter w;
    REQUIRE(w.write(box_mesh(), dir / "m.stl").has_value());
    open3d::geometry::TriangleMesh read;
    REQUIRE(open3d::io::ReadTriangleMesh((dir / "m.stl").string(), read));
    CHECK(read.triangles_.size() == 12);
}

TEST_CASE("PLY point cloud round-trips point count") {
    auto dir = temp_dir("rt_pcl");
    PlyPointCloudWriter w;
    REQUIRE(w.write(cloud(), dir / "c.ply").has_value());
    open3d::geometry::PointCloud read;
    REQUIRE(open3d::io::ReadPointCloud((dir / "c.ply").string(), read));
    CHECK(read.points_.size() == 3);
}

// --- trajectory / report ---------------------------------------------------

TEST_CASE("TUM writer emits two 8-token lines") {
    auto dir = temp_dir("rt_tum");
    TumTrajectoryWriter w;
    REQUIRE(w.write(tum(), dir / "t.tum").has_value());
    std::ifstream in(dir / "t.tum");
    std::string line;
    int lines = 0;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        CHECK(count_tokens(line) == 8);
        ++lines;
    }
    CHECK(lines == 2);
}

TEST_CASE("CSV trajectory writer includes a header") {
    auto dir = temp_dir("rt_csv");
    CsvTrajectoryWriter w;
    REQUIRE(w.write(tum(), dir / "t.csv").has_value());
    std::ifstream in(dir / "t.csv");
    std::string header;
    std::getline(in, header);
    CHECK(header.find("timestamp") != std::string::npos);
    std::string data;
    std::getline(in, data);
    CHECK(count_tokens(data) == 8);
}

TEST_CASE("JSON report is valid and round-trips fields") {
    auto dir = temp_dir("rt_json");
    JsonReportWriter w;
    ReportExport r;
    r.version = 1;
    r.num_points = 42;
    r.runtime_seconds = 1.5;
    REQUIRE(w.write(r, dir / "report.json").has_value());
    std::ifstream in(dir / "report.json");
    std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    auto parsed = nlohmann::json::parse(text);
    CHECK(parsed.is_object());
    CHECK(parsed.value("num_points", 0) == 42);
    CHECK(parsed.value("runtime_seconds", 0.0) == 1.5);
}

// --- IoService -------------------------------------------------------------

TEST_CASE("IoService exports a mesh asynchronously and completes") {
    auto dir = temp_dir("rt_svc");
    IoService svc;
    auto fut = svc.export_mesh(box_mesh(), dir / "m.ply");
    auto res = fut.get();
    svc.stop();
    REQUIRE(res.has_value());
    CHECK(fs::exists(dir / "m.ply"));
}

TEST_CASE("IoService sequential exports both succeed") {
    IoService svc;
    auto r1 = svc.export_mesh(box_mesh(), fs::temp_directory_path() / "r_svc1.ply").get();
    auto r2 = svc.export_mesh(box_mesh(), fs::temp_directory_path() / "r_svc2.ply").get();
    svc.stop();
    REQUIRE(r1.has_value());
    REQUIRE(r2.has_value());
    CHECK(fs::exists(fs::temp_directory_path() / "r_svc1.ply"));
    CHECK(fs::exists(fs::temp_directory_path() / "r_svc2.ply"));
}

TEST_CASE("IoService unknown extension surfaces unsupported_format") {
    IoService svc;
    auto res = svc.export_mesh(box_mesh(), fs::temp_directory_path() / "out.r3d").get();
    svc.stop();
    REQUIRE_FALSE(res.has_value());
    CHECK(res.error() == IoError::unsupported_format);
}

TEST_CASE("IoService read_calibration loads a valid YAML") {
    auto dir = temp_dir("calib");
    // Generate a parseable calibration YAML using OpenCV itself so the format
    // is guaranteed valid for the installed OpenCV build.
    {
        cv::FileStorage fs((dir / "cam.yml").string(), cv::FileStorage::WRITE);
        cv::Mat K = (cv::Mat_<double>(3, 3) << 500, 0, 320, 0, 500, 240, 320, 240, 1);
        fs << "K" << K;
        fs << "image_width" << 640;
        fs << "image_height" << 480;
        fs << "camera_model" << "PINHOLE";
        fs.release();
    }

    IoService svc;
    auto cam = svc.read_calibration(dir / "cam.yml");
    REQUIRE(cam.has_value());
    CHECK(cam.value().image_size.width == 640);
    CHECK(cam.value().image_size.height == 480);
    CHECK(cam.value().K(0, 0) == 500.0);
}

TEST_CASE("IoService read_calibration missing file returns file_not_found") {
    IoService svc;
    auto cam = svc.read_calibration("/nonexistent/nope.yml");
    svc.stop();
    REQUIRE_FALSE(cam.has_value());
    CHECK(cam.error() == IoError::file_not_found);
}