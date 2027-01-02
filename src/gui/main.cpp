//
// Reconstruct3D GUI (Open3D 0.20 visualization::gui)
//
// Layout (UE5-inspired docked editor):
//   Menubar
//   Toolbar   [Run] [Stop]  [Reset view]                    [state]
//   Body      [World Outliner] | [Viewport (stretch)] | [Details tabs]
//   Statusbar status ............................ progress label [bar]
//
// Layout rules that Open3D's gui enforces (and the previous version broke):
//   * Horiz::MakeFixed()/MakeStretch() create leaf spacer widgets, NOT
//     containers. Fixed-width docks are real Vert/ScrollableVert layouts with
//     Vert::SetPreferredWidth(); stretch children are layouts with
//     SetPreferredWidth(Widget::DIM_GROW) or SceneWidget itself.
//   * Every widget has exactly one parent.
//   * The viewport is the only stretch child of the centre column; side docks
//     and the status bar have fixed sizes.
//   * Each control sits in its own row: caption above, control below.
//   * Widget, scene and state changes happen only on the main thread.
//   * Export never blocks the UI thread; IoService's future is awaited on a
//     worker and the result is marshalled back with PostToMainThread().
//   * On close all strong references to the window/scene are released before
//     Application::Run() destroys the Filament engine; otherwise Filament
//     destroys material instances that are still referenced by renderables.
//
// Run/Stop drive an in-GUI demo pipeline (procedural torus + camera path) that
// publishes immutable snapshots; wire the same snapshot path to the real
// tracker/dense pipeline when it lands.
//
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <open3d/Open3D.h>
#include <open3d/visualization/gui/Application.h>
#include <open3d/visualization/gui/Button.h>
#include <open3d/visualization/gui/Checkbox.h>
#include <open3d/visualization/gui/Combobox.h>
#include <open3d/visualization/gui/Label.h>
#include <open3d/visualization/gui/Layout.h>
#include <open3d/visualization/gui/Menu.h>
#include <open3d/visualization/gui/ProgressBar.h>
#include <open3d/visualization/gui/SceneWidget.h>
#include <open3d/visualization/gui/Slider.h>
#include <open3d/visualization/gui/TabControl.h>
#include <open3d/visualization/gui/TreeView.h>
#include <open3d/visualization/gui/Window.h>
#include <open3d/visualization/rendering/Open3DScene.h>

#include "io/ioservice.h"

namespace gui = open3d::visualization::gui;
namespace rendering = open3d::visualization::rendering;
namespace geom = open3d::geometry;
namespace io = reconstruct3d::io;

namespace {

enum class AppState { Idle, Running, Exporting, Done, Error };
enum class ExportKind { PointCloudPly, MeshObj, TrajectoryTum, ReportJson };

enum CommandId : int {
    kCmdCapture = 101,
    kCmdMedia = 102,
    kCmdExportPly = 103,
    kCmdExportObj = 104,
    kCmdQuit = 105,
    kCmdExportTum = 106,
    kCmdExportJson = 107,
    kCmdRun = 108,
    kCmdStop = 109,
    kCmdResetView = 201,
    kCmdToggleAxes = 202,
    kCmdToggleOutliner = 203,
    kCmdToggleDetails = 204,
    kCmdShowInput = 205,
    kCmdShowDisplay = 206,
    kCmdShowExport = 207,
    kCmdShowWorldPartition = 208,
    kCmdShowBlueprint = 209,
};

enum TabIndex : int {
    kTabInput = 0,
    kTabDisplay,
    kTabExport,
    kTabWorld,
    kTabBlueprint,
    kTabCount
};
enum LayerIndex : int { kLayerCloud = 0, kLayerMesh, kLayerPath, kLayerCount };

// Dark editor palette. Open3D's Theme is read-only in 0.20, so accents go on
// labels and the viewport background rather than on panel chrome.
const Eigen::Vector4f kViewportBg(0.075f, 0.080f, 0.090f, 1.0f);
const gui::Color kTextDim(0.60f, 0.63f, 0.68f);
const gui::Color kAccent(0.29f, 0.66f, 1.00f);
const gui::Color kOk(0.42f, 0.84f, 0.52f);
const gui::Color kErr(0.97f, 0.42f, 0.40f);

constexpr int kGridCols = 4;
constexpr int kGridRows = 6;
constexpr int kDemoSteps = 30;

// One renderable layer: scene name, outliner label, current geometry pointer,
// material, and the two widgets that control visibility (display = truth).
struct Layer {
    const char* sceneName;
    const char* label;
    const geom::Geometry3D* geometry;
    rendering::MaterialRecord material;
    std::shared_ptr<gui::Checkbox> display;
    std::shared_ptr<gui::CheckableTextTreeCell> outliner;
};

// Immutable UI snapshot published by the worker; readers hold shared_ptr<const>.
struct Snapshot {
    std::vector<Eigen::Vector3d> points;
    std::vector<Eigen::Vector3d> colors;
    std::vector<Eigen::Vector3d> vertices;
    std::vector<Eigen::Vector3d> vertexColors;
    std::vector<std::array<int, 3>> triangles;
    std::vector<reconstruct3d::TrajectorySample> trajectory;
    int step = 0;
    int totalSteps = 0;
    bool meshReady = false;
    bool done = false;
    double runtimeSeconds = 0.0;
};

const char* to_string(AppState state) {
    switch (state) {
        case AppState::Idle: return "Idle";
        case AppState::Running: return "Running";
        case AppState::Exporting: return "Exporting";
        case AppState::Done: return "Done";
        case AppState::Error: return "Error";
    }
    return "Unknown";
}

const gui::Color& stateColor(AppState state) {
    switch (state) {
        case AppState::Done: return kOk;
        case AppState::Error: return kErr;
        case AppState::Running:
        case AppState::Exporting: return kAccent;
        case AppState::Idle: break;
    }
    return kTextDim;
}

std::shared_ptr<gui::Label> dimLabel(const char* text) {
    auto label = std::make_shared<gui::Label>(text);
    label->SetTextColor(kTextDim);
    return label;
}

std::string fmt2(double value) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.2f", value);
    return buf;
}

// ---------------------------------------------------------------------------
// Demo scene generation (procedural torus, point cloud and orbit trajectory).
// ---------------------------------------------------------------------------
Eigen::Vector3d hsvToRgb(double h, double s, double v) {
    h = h - std::floor(h);
    double c = v * s;
    double x = c * (1.0 - std::abs(std::fmod(h * 6.0, 2.0) - 1.0));
    double m = v - c;
    double r = 0.0, g = 0.0, b = 0.0;
    switch (static_cast<int>(h * 6.0) % 6) {
        case 0: r = c; g = x; break;
        case 1: r = x; g = c; break;
        case 2: g = c; b = x; break;
        case 3: g = x; b = c; break;
        case 4: r = x; b = c; break;
        default: r = c; b = x; break;
    }
    return Eigen::Vector3d(r + m, g + m, b + m);
}

Eigen::Quaterniond lookAtQuaternion(const Eigen::Vector3d& eye,
                                    const Eigen::Vector3d& target) {
    const Eigen::Vector3d forward = (target - eye).normalized();
    Eigen::Vector3d right = forward.cross(Eigen::Vector3d::UnitY());
    if (right.squaredNorm() < 1e-8) right = Eigen::Vector3d::UnitX();
    right.normalize();
    const Eigen::Vector3d up = right.cross(forward);
    Eigen::Matrix3d rotation;
    rotation.col(0) = right;
    rotation.col(1) = up;
    rotation.col(2) = -forward;
    return Eigen::Quaterniond(rotation).normalized();
}

struct FullScene {
    std::vector<Eigen::Vector3d> points;
    std::vector<Eigen::Vector3d> colors;
    std::vector<Eigen::Vector3d> vertices;
    std::vector<Eigen::Vector3d> vertexColors;
    std::vector<std::array<int, 3>> triangles;
    std::vector<reconstruct3d::TrajectorySample> trajectory;
};

FullScene buildDemoScene() {
    constexpr double kPi = 3.14159265358979323846;
    constexpr int kU = 72;
    constexpr int kV = 36;
    constexpr double kMajor = 1.15;
    constexpr double kMinor = 0.42;

    auto torusPoint = [&](double theta, double phi) {
        const double ring = kMajor + kMinor * std::cos(phi);
        return Eigen::Vector3d(ring * std::cos(theta), kMinor * std::sin(phi),
                               ring * std::sin(theta));
    };
    auto torusNormal = [&](double theta, double phi) {
        return Eigen::Vector3d(std::cos(phi) * std::cos(theta), std::sin(phi),
                               std::cos(phi) * std::sin(theta));
    };

    FullScene scene;

    // Mesh.
    scene.vertices.reserve(kU * kV);
    scene.vertexColors.reserve(kU * kV);
    for (int i = 0; i < kU; ++i) {
        const double theta = 2.0 * kPi * i / kU;
        for (int j = 0; j < kV; ++j) {
            const double phi = 2.0 * kPi * j / kV;
            scene.vertices.push_back(torusPoint(theta, phi));
            scene.vertexColors.push_back(
                    hsvToRgb(0.56 + 0.33 * i / kU, 0.52, 0.96));
        }
    }
    scene.triangles.reserve(kU * kV * 2);
    for (int i = 0; i < kU; ++i) {
        for (int j = 0; j < kV; ++j) {
            const int a = i * kV + j;
            const int b = ((i + 1) % kU) * kV + j;
            const int c = ((i + 1) % kU) * kV + (j + 1) % kV;
            const int d = i * kV + (j + 1) % kV;
            scene.triangles.push_back({a, d, c});
            scene.triangles.push_back({a, c, b});
        }
    }

    // Point cloud sampled on the torus with a thin outward offset.
    std::mt19937 rng(20261231u);
    std::uniform_real_distribution<double> angle(0.0, 2.0 * kPi);
    std::uniform_real_distribution<double> offset(0.004, 0.012);
    constexpr int kPointCount = 12000;
    scene.points.reserve(kPointCount);
    scene.colors.reserve(kPointCount);
    for (int n = 0; n < kPointCount; ++n) {
        const double theta = angle(rng);
        const double phi = angle(rng);
        const Eigen::Vector3d normal = torusNormal(theta, phi);
        scene.points.push_back(torusPoint(theta, phi) + normal * offset(rng));
        scene.colors.push_back(
                hsvToRgb(0.55 + 0.34 * theta / (2.0 * kPi) +
                                 0.02 * std::sin(phi),
                         0.64, 0.98));
    }

    // Camera trajectory orbiting and descending around the torus.
    constexpr int kKeyframes = 36;
    scene.trajectory.reserve(kKeyframes);
    for (int k = 0; k < kKeyframes; ++k) {
        const double t = static_cast<double>(k) / (kKeyframes - 1);
        const double theta = -0.4 + t * 2.0 * kPi * 1.15;
        const double radius = 3.6 - 0.9 * t;
        const double height = 1.55 - 2.6 * t + 0.25 * std::sin(theta * 2.0);
        const Eigen::Vector3d eye(radius * std::cos(theta), height,
                                  radius * std::sin(theta));
        const Eigen::Vector3d target(0.0, 0.15 - 0.2 * t, 0.0);
        reconstruct3d::TrajectorySample sample;
        sample.timestamp = k * 0.12;
        sample.t = eye;
        sample.q = lookAtQuaternion(eye, target);
        scene.trajectory.push_back(sample);
    }
    return scene;
}

// Worker that publishes progressive immutable snapshots (latest wins).
class DemoRunner {
public:
    ~DemoRunner() { stop(); }

    void start() {
        stop();
        stop_.store(false);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_.reset();
        }
        active_.store(true);
        worker_ = std::thread([this]() { run(); });
    }

    void stop() {
        stop_.store(true);
        join();
        active_.store(false);
    }

    // Non-blocking: signal the worker to exit without waiting on the UI thread.
    // The run loop sets active_ to false and returns; join later once idle.
    void requestStop() { stop_.store(true); }

    void join() {
        if (worker_.joinable()) {
            if (worker_.get_id() != std::this_thread::get_id()) worker_.join();
        }
    }

    bool isActive() const { return active_.load(); }

    std::shared_ptr<const Snapshot> latest() {
        std::lock_guard<std::mutex> lock(mutex_);
        return latest_;
    }

private:
    void publish(std::shared_ptr<Snapshot> snapshot) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = std::move(snapshot);
    }

    void run() {
        FullScene scene = buildDemoScene();
        constexpr int kStepMs = 60;
        for (int step = 0; step < kDemoSteps; ++step) {
            for (int slice = 0; slice < kStepMs / 10; ++slice) {
                if (stop_.load()) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
            if (stop_.load()) break;

            auto snapshot = std::make_shared<Snapshot>();
            snapshot->step = step + 1;
            snapshot->totalSteps = kDemoSteps;
            snapshot->done = (step + 1 >= kDemoSteps);
            snapshot->meshReady = snapshot->done;
            snapshot->runtimeSeconds = (step + 1) * (kStepMs / 1000.0);

            const std::size_t pointCount =
                    scene.points.size() * (step + 1) / kDemoSteps;
            snapshot->points.assign(scene.points.begin(),
                                    scene.points.begin() + pointCount);
            snapshot->colors.assign(scene.colors.begin(),
                                    scene.colors.begin() + pointCount);

            if (snapshot->meshReady) {
                snapshot->vertices = scene.vertices;
                snapshot->vertexColors = scene.vertexColors;
                snapshot->triangles = scene.triangles;
            }

            const std::size_t poseCount = std::clamp<std::size_t>(
                    scene.trajectory.size() * (step + 1) / kDemoSteps, 2,
                    scene.trajectory.size());
            snapshot->trajectory.assign(scene.trajectory.begin(),
                                        scene.trajectory.begin() + poseCount);
            publish(std::move(snapshot));
        }
        active_.store(false);
    }

    std::mutex mutex_;
    std::shared_ptr<const Snapshot> latest_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> active_{false};
    std::thread worker_;
};

// Tracks window validity with a single atomic source of truth and enforces
// frame deferral after minimize/restore so the UI never touches a Vulkan
// swapchain that Open3D is still recreating.
struct WindowSync {
    std::atomic<bool> valid{true};
    std::atomic<int> deferFrames{0};

    struct Frame {
        bool valid;
        bool deferred;
        int w;
        int h;
    };

    // Single GetSize() per tick. Returns the current frame state; when the
    // window was just restored, the next 2 frames are deferred.
    Frame beginFrame(gui::Window& window) {
        const gui::Size size = window.GetSize();  // Size{width, height}
        const int w = size.width;
        const int h = size.height;
        const bool nowValid = h > 0;
        if (valid.load() != nowValid) {
            valid.store(nowValid);
            if (nowValid) deferFrames.store(2);
        }
        const int d = deferFrames.load();
        if (d > 0) {
            deferFrames.store(d - 1);
            return {nowValid, true, w, h};
        }
        return {nowValid, false, w, h};
    }
};

// Centralizes the runner/render lifecycle. The UI tick never blocks on the
// worker thread: stopping/finishing is deferred to a subsequent tick so the
// main thread is never deadlocked by PostToMainThread round-trips.
class AppController {
public:
    enum class Phase { Idle, Running, Stopping, Done, Exporting, Error };

    using ApplyLatest = std::function<bool(bool windowValid)>;
    using OnFinished = std::function<void()>;
    using OnStopped = std::function<void()>;
    using OnRefresh = std::function<void()>;

    AppController(gui::Window& window, DemoRunner& runner, ApplyLatest applyLatest,
                  OnFinished onFinished, OnStopped onStopped, OnRefresh onRefresh)
        : window_(window),
          runner_(runner),
          applyLatest_(std::move(applyLatest)),
          onFinished_(std::move(onFinished)),
          onStopped_(std::move(onStopped)),
          onRefresh_(std::move(onRefresh)) {}

    void startRun() {
        if (phase_ == Phase::Done) phase_ = Phase::Idle;  // allow restart
        if (phase_ != Phase::Idle) return;
        phase_ = Phase::Running;
        runner_.start();
        if (onRefresh_) onRefresh_();
    }

    void requestStop() {
        if (phase_ != Phase::Running) return;
        phase_ = Phase::Stopping;
        runner_.requestStop();  // non-blocking; join deferred
        if (onRefresh_) onRefresh_();
    }

    void tick() {
        const auto f = sync_.beginFrame(window_);
        if (!f.valid) {
            if (phase_ == Phase::Running) requestStop();
            return;
        }
        if (f.deferred) return;  // skip rendering during Vulkan transition

        // Execute a join scheduled on a previous tick (never inline in tick).
        if (pending_ != Deferred::None) {
            runner_.join();
            if (pending_ == Deferred::Finish) {
                phase_ = Phase::Done;
                if (onFinished_) onFinished_();
            } else {
                phase_ = Phase::Idle;
                if (onStopped_) onStopped_();
            }
            pending_ = Deferred::None;
            if (onRefresh_) onRefresh_();
            return;
        }

        if (applyLatest_ && applyLatest_(f.valid) && onRefresh_) onRefresh_();

        if (phase_ == Phase::Running && !runner_.isActive()) {
            pending_ = Deferred::Finish;  // join next tick
        } else if (phase_ == Phase::Stopping && !runner_.isActive()) {
            pending_ = Deferred::Stop;    // join next tick
        }
    }

    Phase phase() const { return phase_; }

private:
    enum class Deferred { None, Finish, Stop };

    gui::Window& window_;
    DemoRunner& runner_;
    ApplyLatest applyLatest_;
    OnFinished onFinished_;
    OnStopped onStopped_;
    OnRefresh onRefresh_;
    WindowSync sync_;
    Phase phase_ = Phase::Idle;
    Deferred pending_ = Deferred::None;
};
    // Open3D lays out widgets even while minimized. Ignore empty frames so the
    // viewport keeps its last valid size and no 0-sized texture is created.
    class SafeSceneWidget : public gui::SceneWidget {
    public:
        void SetFrame(const gui::Rect& frame) override {
            if (frame.width <= 0 || frame.height <= 0) return;
            gui::SceneWidget::SetFrame(frame);
        }
    };
}  // namespace
#include <colmap/controllers/option_manager.h>
#include <colmap/util/logging.h>
#include <colmap/util/string.h>
int main(int argc/*argc*/, char*argv /*argv*/[]) {
    colmap::InitializeGlog(argv);

  std::string message = "COLMAP";
  colmap::OptionManager options;
  options.AddDefaultOption("message", &message);



  std::cout << colmap::StringPrintf("Success: %s C++ API is working!\n", message.c_str());


    auto& app = gui::Application::GetInstance();
    app.Initialize();

    auto window = std::make_shared<gui::Window>("Reconstruct3D", 1440, 880);

    // All sizes derive from the scaled theme font (em) so padding tracks DPI.
    const auto& theme = window->GetTheme();
    const int em = theme.font_size;
    const int pad = std::max(4, em / 2);
    const int gap = std::max(3, em / 3);
    const int sectionGap = std::max(6, static_cast<int>(0.8f * em));
    auto px = [em](float ems) { return static_cast<int>(ems * em + 0.5f); };
    auto margins = [](int horiz, int vert) { return gui::Margins(horiz, vert); };

    // ------------------------------------------------------------------ menus
    auto fileMenu = std::make_shared<gui::Menu>();
    fileMenu->AddItem("Run", kCmdRun);
    fileMenu->AddItem("Stop", kCmdStop);
    fileMenu->AddSeparator();
    fileMenu->AddItem("Capture from Camera", kCmdCapture);
    fileMenu->AddItem("Media input...", kCmdMedia);
    fileMenu->AddSeparator();
    fileMenu->AddItem("Export point cloud (PLY)...", kCmdExportPly);
    fileMenu->AddItem("Export mesh (OBJ)...", kCmdExportObj);
    fileMenu->AddItem("Export trajectory (TUM)...", kCmdExportTum);
    fileMenu->AddItem("Export report (JSON)...", kCmdExportJson);
    fileMenu->AddSeparator();
    fileMenu->AddItem("Quit", kCmdQuit);

    auto viewMenu = std::make_shared<gui::Menu>();
    viewMenu->AddItem("Reset view", kCmdResetView);
    viewMenu->AddItem("Toggle axes", kCmdToggleAxes);
    viewMenu->AddSeparator();
    viewMenu->AddItem("Toggle outliner", kCmdToggleOutliner);
    viewMenu->AddItem("Toggle details panel", kCmdToggleDetails);
    viewMenu->AddSeparator();
    viewMenu->AddItem("Go to Input", kCmdShowInput);
    viewMenu->AddItem("Go to Display", kCmdShowDisplay);
    viewMenu->AddItem("Go to Export", kCmdShowExport);
    viewMenu->AddItem("Go to World Partition", kCmdShowWorldPartition);
    viewMenu->AddItem("Go to Blueprint", kCmdShowBlueprint);

    auto menubar = std::make_shared<gui::Menu>();
    menubar->AddMenu("File", fileMenu);
    menubar->AddMenu("View", viewMenu);
    app.SetMenubar(menubar);

    // --------------------------------------------------------------- viewport
    auto sceneRenderer =
            std::make_shared<rendering::Open3DScene>(window->GetRenderer());
    sceneRenderer->SetBackground(kViewportBg);
    sceneRenderer->ShowAxes(true);

    auto scene = std::make_shared<SafeSceneWidget>();;
    scene->SetScene(sceneRenderer);
    scene->SetViewControls(gui::SceneWidget::Controls::ROTATE_CAMERA);

    // Geometry objects are replaced on the main thread as snapshots arrive.
    auto cloudGeom = std::make_shared<geom::PointCloud>();
    auto meshGeom = std::make_shared<geom::TriangleMesh>();
    auto pathGeom = std::make_shared<geom::LineSet>();

    rendering::MaterialRecord cloudMat;
    cloudMat.shader = "defaultUnlit";
    cloudMat.point_size = 4.0f;
    rendering::MaterialRecord meshMat;
    meshMat.shader = "defaultLit";
    meshMat.base_color = {0.92f, 0.94f, 0.98f, 1.0f};
    meshMat.base_roughness = 0.55f;
    meshMat.base_metallic = 0.05f;
    meshMat.sRGB_vertex_color = true;
    rendering::MaterialRecord pathMat;
    pathMat.shader = "unlitLine";
    pathMat.line_width = 2.0f;
    pathMat.base_color = {1.0f, 1.0f, 1.0f, 1.0f};

    std::array<Layer, kLayerCount> layers{{
            {"cloud", "Point cloud", cloudGeom.get(), cloudMat, nullptr,
             nullptr},
            {"mesh", "Mesh", meshGeom.get(), meshMat, nullptr, nullptr},
            {"path", "Camera path", pathGeom.get(), pathMat, nullptr, nullptr},
    }};

    // ---------------------------------------------------------------- widgets
    auto runButton = std::make_shared<gui::Button>("Run");
    auto stopButton = std::make_shared<gui::Button>("Stop");
    auto resetViewButton = std::make_shared<gui::Button>("Reset view");
    runButton->SetPaddingEm(0.9f, 0.45f);
    stopButton->SetPaddingEm(0.9f, 0.45f);
    resetViewButton->SetPaddingEm(0.7f, 0.45f);
    stopButton->SetEnabled(false);
    auto stateLabel = std::make_shared<gui::Label>(to_string(AppState::Idle));
    stateLabel->SetTextColor(kTextDim);

    auto statusLabel = std::make_shared<gui::Label>("Ready");
    auto progressLabel = std::make_shared<gui::Label>("");
    progressLabel->SetTextColor(kTextDim);

    auto progressBar = std::make_shared<gui::ProgressBar>();
    progressBar->SetValue(0.0f);

    auto viewportInfo = std::make_shared<gui::Label>("No data loaded");
    viewportInfo->SetTextColor(kTextDim);

    // Input tab widgets.
    auto sourceCombo = std::make_shared<gui::Combobox>();
    sourceCombo->AddItem("Media");
    sourceCombo->AddItem("Camera");
    sourceCombo->SetSelectedIndex(0);

    auto featureCombo = std::make_shared<gui::Combobox>();
    featureCombo->AddItem("SIFT");
    featureCombo->AddItem("ORB");
    featureCombo->SetSelectedIndex(0);

    auto threshold = std::make_shared<gui::Slider>(gui::Slider::DOUBLE);
    threshold->SetLimits(0.0, 1.0);
    threshold->SetValue(0.5);
    auto thresholdValue = std::make_shared<gui::Label>("0.50");
    thresholdValue->SetTextColor(kTextDim);

    auto pointSize = std::make_shared<gui::Slider>(gui::Slider::DOUBLE);
    pointSize->SetLimits(1.0, 10.0);
    pointSize->SetValue(4.0);
    auto pointSizeValue = std::make_shared<gui::Label>("4.0");
    pointSizeValue->SetTextColor(kTextDim);

    // Display: layer checkboxes are the single source of truth.
    for (int i = 0; i < kLayerCount; ++i) {
        layers[i].display = std::make_shared<gui::Checkbox>(layers[i].label);
        layers[i].display->SetChecked(i != kLayerMesh);
    }
    auto axesCheck = std::make_shared<gui::Checkbox>("Show axes");
    axesCheck->SetChecked(true);
    auto gridCheck = std::make_shared<gui::Checkbox>("Show world grid");

    // Export.
    auto exportPly = std::make_shared<gui::Button>("Point cloud  (.ply)");
    auto exportObj = std::make_shared<gui::Button>("Mesh  (.obj)");
    auto exportTum = std::make_shared<gui::Button>("Trajectory  (.tum)");
    auto exportJson = std::make_shared<gui::Button>("Report  (.json)");
    for (auto* button : {exportPly.get(), exportObj.get(), exportTum.get(),
                         exportJson.get()}) {
        button->SetPaddingEm(0.7f, 0.45f);
        button->SetEnabled(false);
    }
    auto exportNote = dimLabel("Output files are written to the working directory.");

    // World partition: tile checkboxes are the load/unload signal.
    auto grid = std::make_shared<gui::VGrid>(kGridCols, gap / 2 + 2);
    std::vector<std::shared_ptr<gui::Checkbox>> tiles;
    for (int r = 0; r < kGridRows; ++r) {
        for (int c = 0; c < kGridCols; ++c) {
            const std::string text = std::to_string(c) + "," + std::to_string(r);
            auto tile = std::make_shared<gui::Checkbox>(text.c_str());
            tile->SetChecked(true);
            tile->SetTooltip(("Tile (" + text + ")").c_str());
            tiles.push_back(tile);
            grid->AddChild(tile);
        }
    }
    auto loadAll = std::make_shared<gui::Button>("Load all");
    auto unloadAll = std::make_shared<gui::Button>("Unload all");
    auto tileInfo = dimLabel("");

    // Event graph: functional node list (a drag canvas needs a custom widget).
    auto graph = std::make_shared<gui::TreeView>();
    auto addNode = std::make_shared<gui::Button>("Add node");

    // Outliner: populated in the wiring section, after callbacks exist.
    auto outliner = std::make_shared<gui::TreeView>();

    // ------------------------------------------------------------ row helpers
    // Caption above, control below. Controls stretch to the panel width.
    auto field = [&](const char* caption, std::shared_ptr<gui::Widget> control) {
        auto box = std::make_shared<gui::Vert>(std::max(2, gap / 2));
        box->AddChild(dimLabel(caption));
        box->AddChild(control);
        return box;
    };

    auto captionRow = [&](const char* caption, std::shared_ptr<gui::Label> value) {
        auto row = std::make_shared<gui::Horiz>(gap);
        row->AddChild(dimLabel(caption));
        row->AddChild(gui::Horiz::MakeStretch());
        row->AddChild(value);
        return row;
    };

    auto makeSection = [&](const char* title) {
        auto section = std::make_shared<gui::CollapsableVert>(title, gap);
        return section;
    };

    const int dockContentWidth = px(22.0f);

    // ------------------------------------------------------------------ input
    auto inputSection = makeSection("Capture");
    inputSection->AddChild(field("Source", sourceCombo));
    inputSection->AddChild(field("Feature", featureCombo));
    auto thresholdBlock = std::make_shared<gui::Vert>(std::max(2, gap / 2));
    thresholdBlock->AddChild(captionRow("Keyframe threshold", thresholdValue));
    thresholdBlock->AddChild(threshold);
    inputSection->AddChild(thresholdBlock);

    auto inputHint = dimLabel("Configuration is snapshotted when Run is pressed.");
    inputSection->AddChild(inputHint);

    auto inputPanel = std::make_shared<gui::ScrollableVert>(sectionGap, margins(pad, pad));
    inputPanel->SetPreferredWidth(dockContentWidth);
    inputPanel->AddChild(inputSection);

    // ---------------------------------------------------------------- display
    auto displaySection = makeSection("Layers");
    for (auto& layer : layers) displaySection->AddChild(layer.display);
    displaySection->AddChild(axesCheck);
    displaySection->AddChild(gridCheck);

    auto pointSizeBlock = std::make_shared<gui::Vert>(std::max(2, gap / 2));
    pointSizeBlock->AddChild(captionRow("Point size", pointSizeValue));
    pointSizeBlock->AddChild(pointSize);

    auto displayPanel = std::make_shared<gui::ScrollableVert>(sectionGap, margins(pad, pad));
    displayPanel->SetPreferredWidth(dockContentWidth);
    displayPanel->AddChild(displaySection);
    displayPanel->AddChild(pointSizeBlock);

    // ----------------------------------------------------------------- export
    auto exportSection = makeSection("Export");
    exportSection->AddChild(exportPly);
    exportSection->AddChild(exportObj);
    exportSection->AddChild(exportTum);
    exportSection->AddChild(exportJson);
    exportSection->AddChild(exportNote);

    auto exportPanel = std::make_shared<gui::ScrollableVert>(sectionGap, margins(pad, pad));
    exportPanel->SetPreferredWidth(dockContentWidth);
    exportPanel->AddChild(exportSection);

    // --------------------------------------------------------- world partition
    auto worldSection = makeSection("World Partition");
    worldSection->AddChild(tileInfo);
    worldSection->AddChild(grid);
    auto worldButtons = std::make_shared<gui::Horiz>(gap);
    worldButtons->AddChild(loadAll);
    worldButtons->AddChild(unloadAll);
    worldButtons->AddChild(gui::Horiz::MakeStretch());
    worldSection->AddChild(worldButtons);

    auto worldPanel = std::make_shared<gui::ScrollableVert>(sectionGap, margins(pad, pad));
    worldPanel->SetPreferredWidth(dockContentWidth);
    worldPanel->AddChild(worldSection);

    // ---------------------------------------------------------------- blueprint
    auto graphSection = makeSection("Event Graph");
    graphSection->AddChild(graph);

    auto graphPanel = std::make_shared<gui::ScrollableVert>(sectionGap, margins(pad, pad));
    graphPanel->SetPreferredWidth(dockContentWidth);
    graphPanel->AddChild(graphSection);
    graphPanel->AddChild(addNode);

    // ------------------------------------------------------------------- tabs
    auto tabs = std::make_shared<gui::TabControl>();
    tabs->AddTab("Input", inputPanel);
    tabs->AddTab("Display", displayPanel);
    tabs->AddTab("Export", exportPanel);
    tabs->AddTab("World", worldPanel);
    tabs->AddTab("Blueprint", graphPanel);

    // Left dock: World Outliner. A real Vert layout with a fixed preferred
    // width; ScrollableVert clips/scrolls tall trees.
    auto outlinerSection = makeSection("World Outliner");
    outlinerSection->AddChild(outliner);
    auto outlinerPanel =
            std::make_shared<gui::ScrollableVert>(sectionGap, margins(pad, pad));
    outlinerPanel->SetPreferredWidth(px(16.5f));
    outlinerPanel->AddChild(outlinerSection);

    // Centre column: toolbar + viewport header + stretch scene.
    auto toolbar = std::make_shared<gui::Horiz>(gap, margins(pad, gap));
    toolbar->AddChild(runButton);
    toolbar->AddChild(stopButton);
    toolbar->AddFixed(px(0.75f));
    toolbar->AddChild(resetViewButton);
    toolbar->AddChild(gui::Horiz::MakeStretch());
    toolbar->AddChild(stateLabel);

    auto viewportHeader =
            std::make_shared<gui::Horiz>(gap, margins(pad, std::max(2, gap / 2)));
    viewportHeader->AddChild(dimLabel("Perspective  ·  Orbit  ·  PBR"));
    viewportHeader->AddChild(gui::Horiz::MakeStretch());
    viewportHeader->AddChild(viewportInfo);

    auto centerColumn = std::make_shared<gui::Vert>(0);
    centerColumn->SetPreferredWidth(gui::Widget::DIM_GROW);
    centerColumn->AddChild(toolbar);
    centerColumn->AddChild(viewportHeader);
    centerColumn->AddChild(scene);  // SceneWidget stretches to fill the rest

    // Body: [outliner | viewport | details tabs].
    auto body = std::make_shared<gui::Horiz>(0);
    body->SetPreferredHeight(gui::Widget::DIM_GROW);
    body->AddChild(outlinerPanel);
    body->AddChild(centerColumn);
    body->AddChild(tabs);

    // Bottom status bar with a fixed-height row; progress bar centred in it.
    const int statusHeight = px(2.5f);
    const int barHeight = std::max(3, static_cast<int>(std::ceil(0.25f * em)));
    auto progressBox = std::make_shared<gui::Vert>(
            0, margins(0, std::max(0, (statusHeight - barHeight) / 2)));
    progressBox->SetPreferredWidth(px(13.0f));
    progressBox->AddChild(progressBar);

    auto statusBar = std::make_shared<gui::Horiz>(
            gap, margins(pad, std::max(2, gap / 2)));
    statusBar->SetPreferredHeight(statusHeight);
    statusBar->AddChild(statusLabel);
    statusBar->AddChild(gui::Horiz::MakeStretch());
    statusBar->AddChild(progressLabel);
    statusBar->AddChild(progressBox);

    auto root = std::make_shared<gui::Vert>(0);
    root->AddChild(body);
    root->AddChild(statusBar);
    window->AddChild(root);

    // ------------------------------------------------------------------ logic
    reconstruct3d::io::IoService ioService;
    DemoRunner runner;
    std::atomic<bool> exporting{false};
    std::thread exportWorker;
    AppState state = AppState::Idle;

    io::PointCloudExport cloudPayload;
    io::MeshExport meshPayload;
    io::TrajectoryExport trajPayload;
    io::ReportExport reportPayload;
    bool haveData = false;
    int lastAppliedStep = -1;

    auto setStatus = [&](const std::string& message, const gui::Color& color) {
        statusLabel->SetText(message.c_str());
        statusLabel->SetTextColor(color);
    };

    auto setState = [&](AppState next, const std::string& message) {
        state = next;
        stateLabel->SetText(to_string(next));
        stateLabel->SetTextColor(stateColor(next));
        setStatus(message, stateColor(next));
    };

    // Scene visibility from the Display checkboxes. Main thread only. Empty
    // layers are skipped so we never hand Filament empty buffers.
    auto rebuildScene = [&]() {
        for (auto& layer : layers) sceneRenderer->RemoveGeometry(layer.sceneName);
        int shown = 0;
        for (auto& layer : layers) {
            if (!layer.display->IsChecked() || !layer.geometry ||
                layer.geometry->IsEmpty()) {
                continue;
            }
            sceneRenderer->AddGeometry(layer.sceneName, layer.geometry,
                                       layer.material);
            ++shown;
        }

        std::string info;
        if (haveData) {
            info = std::to_string(cloudPayload.points.size()) + " pts  ·  " +
                   std::to_string(meshPayload.triangles.size()) + " tris  ·  " +
                   std::to_string(trajPayload.samples.size()) + " poses";
            info += "  ·  " + std::to_string(shown) + " layers";
        } else {
            info = "No data loaded  ·  " + std::to_string(shown) + " layers";
        }
        viewportInfo->SetText(info.c_str());
    };

    auto refreshActions = [&]() {
        const bool running = (state == AppState::Running);
        runButton->SetEnabled(!running && state != AppState::Exporting);
        stopButton->SetEnabled(running);
        menubar->SetEnabled(kCmdRun, !running && state != AppState::Exporting);
        menubar->SetEnabled(kCmdStop, running);

        const bool canExport = haveData && !exporting.load() &&
                               state != AppState::Running &&
                               state != AppState::Exporting;
        exportPly->SetEnabled(canExport && !cloudPayload.points.empty());
        exportObj->SetEnabled(canExport && !meshPayload.triangles.empty());
        exportTum->SetEnabled(canExport && !trajPayload.samples.empty());
        exportJson->SetEnabled(canExport);
        menubar->SetEnabled(kCmdExportPly, canExport && !cloudPayload.points.empty());
        menubar->SetEnabled(kCmdExportObj, canExport && !meshPayload.triangles.empty());
        menubar->SetEnabled(kCmdExportTum, canExport && !trajPayload.samples.empty());
        menubar->SetEnabled(kCmdExportJson, canExport);
    };

    // Convert an immutable snapshot to Open3D geometry + export payloads on the
    // main thread, then push it into the scene.
    auto applySnapshot = [&](const std::shared_ptr<const Snapshot>& snapshot) {
        auto nextCloud = std::make_shared<geom::PointCloud>();
        nextCloud->points_ = snapshot->points;
        if (snapshot->colors.size() == snapshot->points.size()) {
            nextCloud->colors_ = snapshot->colors;
        }
        cloudGeom = nextCloud;
        layers[kLayerCloud].geometry = cloudGeom.get();

        auto nextMesh = std::make_shared<geom::TriangleMesh>();
        if (snapshot->meshReady && !snapshot->triangles.empty()) {
            nextMesh->vertices_ = snapshot->vertices;
            nextMesh->triangles_.reserve(snapshot->triangles.size());
            for (const auto& tri : snapshot->triangles) {
                nextMesh->triangles_.emplace_back(tri[0], tri[1], tri[2]);
            }
            if (snapshot->vertexColors.size() == snapshot->vertices.size()) {
                nextMesh->vertex_colors_ = snapshot->vertexColors;
            }
            nextMesh->ComputeVertexNormals();
        }
        meshGeom = nextMesh;
        layers[kLayerMesh].geometry = meshGeom.get();

        auto nextPath = std::make_shared<geom::LineSet>();
        const auto& traj = snapshot->trajectory;
        if (traj.size() >= 2) {
            nextPath->points_.reserve(traj.size());
            for (const auto& sample : traj) nextPath->points_.push_back(sample.t);
            nextPath->lines_.reserve(traj.size() - 1);
            for (std::size_t i = 0; i + 1 < traj.size(); ++i) {
                nextPath->lines_.emplace_back(static_cast<int>(i),
                                              static_cast<int>(i + 1));
            }
            nextPath->colors_.reserve(traj.size());
            for (std::size_t i = 0; i < traj.size(); ++i) {
                const double t = traj.size() > 1
                                         ? static_cast<double>(i) /
                                                   (traj.size() - 1)
                                         : 0.0;
                nextPath->colors_.emplace_back(0.95 - 0.70 * t, 0.62 + 0.10 * t,
                                               0.25 + 0.75 * t);
            }
        }
        pathGeom = nextPath;
        layers[kLayerPath].geometry = pathGeom.get();

        // Export payloads mirror what is currently visible.
        cloudPayload = io::PointCloudExport{};
        cloudPayload.points = snapshot->points;
        if (snapshot->colors.size() == snapshot->points.size()) {
            std::vector<cv::Vec3b> bgr;
            bgr.reserve(snapshot->colors.size());
            for (const auto& color : snapshot->colors) {
                const double r = std::clamp(color.x(), 0.0, 1.0);
                const double g = std::clamp(color.y(), 0.0, 1.0);
                const double b = std::clamp(color.z(), 0.0, 1.0);
                bgr.emplace_back(static_cast<std::uint8_t>(b * 255.0),
                                 static_cast<std::uint8_t>(g * 255.0),
                                 static_cast<std::uint8_t>(r * 255.0));
            }
            cloudPayload.colors = std::move(bgr);
        }

        meshPayload = io::MeshExport{};
        if (snapshot->meshReady) {
            meshPayload.vertices = snapshot->vertices;
            meshPayload.triangles = snapshot->triangles;
            if (snapshot->vertexColors.size() == snapshot->vertices.size()) {
                std::vector<cv::Vec3b> rgb;
                rgb.reserve(snapshot->vertexColors.size());
                for (const auto& color : snapshot->vertexColors) {
                    const double r = std::clamp(color.x(), 0.0, 1.0);
                    const double g = std::clamp(color.y(), 0.0, 1.0);
                    const double b = std::clamp(color.z(), 0.0, 1.0);
                    rgb.emplace_back(static_cast<std::uint8_t>(r * 255.0),
                                     static_cast<std::uint8_t>(g * 255.0),
                                     static_cast<std::uint8_t>(b * 255.0));
                }
                meshPayload.vertex_colors = std::move(rgb);
            }
        }

        trajPayload = io::TrajectoryExport{};
        trajPayload.samples = snapshot->trajectory;

        reportPayload = io::ReportExport{};
        reportPayload.version = 1;
        reportPayload.runtime_seconds = snapshot->runtimeSeconds;
        reportPayload.num_keyframes =
                static_cast<int>(snapshot->trajectory.size());
        reportPayload.num_points = static_cast<int>(snapshot->points.size());
        reportPayload.num_mesh_triangles =
                snapshot->meshReady
                        ? static_cast<int>(snapshot->triangles.size())
                        : 0;
        reportPayload.voxel_length = 0.02;
        reportPayload.metric_unknown = true;

        haveData = !snapshot->points.empty();
        rebuildScene();
        refreshActions();

        if (snapshot->totalSteps > 0) {
            progressBar->SetValue(static_cast<float>(snapshot->step) /
                                  static_cast<float>(snapshot->totalSteps));
        }
        if (snapshot->done) {
            progressLabel->SetText("Complete");
        } else {
            const std::string stepText =
                    "Step " + std::to_string(snapshot->step) + " / " +
                    std::to_string(snapshot->totalSteps);
            progressLabel->SetText(stepText.c_str());
        }
    };

    // Centralized lifecycle controller. The tick never blocks on the worker:
// stop/finish joins are deferred to a subsequent tick via pending_.
    AppController controller(*window, runner,
                            [&](bool windowValid) -> bool {
                                if (!windowValid) return false;
                                if (auto snapshot = runner.latest();
                                    snapshot &&
                                    snapshot->step != lastAppliedStep) {
                                    lastAppliedStep = snapshot->step;
                                    applySnapshot(snapshot);
                                    return true;
                                }
                                return false;
                            },
                            [&]() {
                                const std::string detail =
                                        "Complete  ·  " +
                                        std::to_string(cloudPayload.points.size()) +
                                        " points  ·  " +
                                        std::to_string(meshPayload.triangles.size()) +
                                        " triangles  ·  " +
                                        std::to_string(trajPayload.samples.size()) +
                                        " keyframes";
                                setState(AppState::Done, detail);
                                progressLabel->SetText("Done");
                                refreshActions();
                            },
                            [&]() {
                                setState(AppState::Idle,
                                         "Stopped  ·  partial result kept");
                                progressLabel->SetText("Stopped");
                                refreshActions();
                            },
                            [&]() { refreshActions(); });

    auto startRun = [&]() {
        if (state == AppState::Running || state == AppState::Exporting) return;
        const std::string source = sourceCombo->GetSelectedValue();
        const std::string feature = featureCombo->GetSelectedValue();
        const std::string message =
                "Running  ·  " + source + "  ·  " + feature + "  ·  threshold " +
                fmt2(threshold->GetDoubleValue());
        setState(AppState::Running, message);
        progressBar->SetValue(0.0f);
        progressLabel->SetText("Starting...");
        // Avoid the stale last step from a previous run being ignored.
        lastAppliedStep = -1;
        controller.startRun();
        refreshActions();
    };

    auto stopRun = [&]() {
        if (state != AppState::Running) return;
        controller.requestStop();
    };

    auto resetView = [&]() {
        geom::AxisAlignedBoundingBox bounds(Eigen::Vector3d(-1, -1, -1),
                                            Eigen::Vector3d(1, 1, 1));
        const geom::Geometry3D* source = nullptr;
        if (cloudGeom && !cloudGeom->IsEmpty()) {
            source = cloudGeom.get();
        } else if (meshGeom && !meshGeom->IsEmpty()) {
            source = meshGeom.get();
        }
        if (source) bounds = source->GetAxisAlignedBoundingBox();
        const Eigen::Vector3f center = bounds.GetCenter().cast<float>();
        const Eigen::Vector3f extent = bounds.GetExtent().cast<float>();
        scene->SetupCamera(60.0f, bounds, center);
        const float distance = std::max(extent.norm(), 1.0f) * 1.35f;
        const Eigen::Vector3f eye =
                center + Eigen::Vector3f(0.75f, 0.55f, 1.0f).normalized() * distance;
        scene->LookAt(center, eye, Eigen::Vector3f(0.0f, 1.0f, 0.0f));
    };

    auto startExport = [&](ExportKind kind) {
        if (exporting.load()) {
            setStatus("An export is already in progress", kTextDim);
            return;
        }
        if (exportWorker.joinable()) exportWorker.join();

        std::string label;
        std::string target;
        std::future<io::Result<void>> fut;
        switch (kind) {
            case ExportKind::PointCloudPly:
                if (cloudPayload.points.empty()) {
                    setStatus("Nothing to export  ·  run a capture first",
                              kTextDim);
                    return;
                }
                target = "output.ply";
                label = "point cloud";
                fut = ioService.export_point_cloud(cloudPayload, target);
                break;
            case ExportKind::MeshObj:
                if (meshPayload.triangles.empty()) {
                    setStatus("No mesh yet  ·  wait for the run to finish",
                              kTextDim);
                    return;
                }
                target = "output.obj";
                label = "mesh";
                fut = ioService.export_mesh(meshPayload, target);
                break;
            case ExportKind::TrajectoryTum:
                if (trajPayload.samples.empty()) {
                    setStatus("No trajectory yet  ·  run a capture first",
                              kTextDim);
                    return;
                }
                target = "output.tum";
                label = "trajectory";
                fut = ioService.export_trajectory(trajPayload, target);
                break;
            case ExportKind::ReportJson:
                if (!haveData) {
                    setStatus("No report yet  ·  run a capture first",
                              kTextDim);
                    return;
                }
                target = "output.json";
                label = "report";
                fut = ioService.export_report(reportPayload, target);
                break;
        }

        exporting.store(true);
        refreshActions();
        setState(AppState::Exporting, "Exporting " + label + "...");
        const std::string saving = "Saving " + target + "...";
        progressLabel->SetText(saving.c_str());

        exportWorker = std::thread([&, future = std::move(fut), target]() mutable {
            auto result = future.get();
            const bool ok = static_cast<bool>(result);
            const std::string detail =
                    ok ? "Saved " + target
                       : "Export failed: " + result.message();
            exporting.store(false);
            app.PostToMainThread(window.get(), [&, ok, detail]() {
                setState(ok ? AppState::Done : AppState::Error, detail);
                progressLabel->SetText(ok ? "Export complete" : "Export failed");
                refreshActions();
            });
        });
    };

    int nodeCount = 0;
    auto appendGraphNode = [&](const std::string& name) {
        graph->AddTextItem(graph->GetRootItem(), name.c_str());
    };

    auto handleCommand = [&](int id) {
        switch (id) {
            case kCmdRun:
                startRun();
                break;
            case kCmdStop:
                stopRun();
                break;
            case kCmdCapture:
                sourceCombo->SetSelectedIndex(1);
                setStatus("Source set to Camera  ·  press Run to start",
                          stateColor(state));
                break;
            case kCmdMedia:
                sourceCombo->SetSelectedIndex(0);
                setStatus("Source set to Media  ·  press Run to start",
                          stateColor(state));
                break;
            case kCmdExportPly: startExport(ExportKind::PointCloudPly); break;
            case kCmdExportObj: startExport(ExportKind::MeshObj); break;
            case kCmdExportTum: startExport(ExportKind::TrajectoryTum); break;
            case kCmdExportJson: startExport(ExportKind::ReportJson); break;
            case kCmdQuit: window->Close(); break;
            case kCmdResetView: resetView(); break;
            case kCmdToggleAxes:
                axesCheck->SetChecked(!axesCheck->IsChecked());
                sceneRenderer->ShowAxes(axesCheck->IsChecked());
                break;
            case kCmdToggleOutliner:
                outlinerPanel->SetVisible(!outlinerPanel->IsVisible());
                window->SetNeedsLayout();
                break;
            case kCmdToggleDetails:
                tabs->SetVisible(!tabs->IsVisible());
                window->SetNeedsLayout();
                break;
            case kCmdShowInput: tabs->SetSelectedTabIndex(kTabInput); break;
            case kCmdShowDisplay: tabs->SetSelectedTabIndex(kTabDisplay); break;
            case kCmdShowExport: tabs->SetSelectedTabIndex(kTabExport); break;
            case kCmdShowWorldPartition:
                tabs->SetSelectedTabIndex(kTabWorld);
                break;
            case kCmdShowBlueprint:
                tabs->SetSelectedTabIndex(kTabBlueprint);
                break;
            default: break;
        }
    };

    const int menuIds[] = {
            kCmdRun,         kCmdStop,          kCmdCapture,
            kCmdMedia,       kCmdExportPly,     kCmdExportObj,
            kCmdExportTum,   kCmdExportJson,    kCmdQuit,
            kCmdResetView,   kCmdToggleAxes,    kCmdToggleOutliner,
            kCmdToggleDetails, kCmdShowInput,   kCmdShowDisplay,
            kCmdShowExport,  kCmdShowWorldPartition, kCmdShowBlueprint};
    for (int id : menuIds) {
        window->SetOnMenuItemActivated(id, [&, id]() { handleCommand(id); });
    }

    // --------------------------------------------------------------- wiring
    runButton->SetOnClicked([&]() { startRun(); });
    stopButton->SetOnClicked([&]() { stopRun(); });
    resetViewButton->SetOnClicked([&]() { resetView(); });

    exportPly->SetOnClicked([&]() { startExport(ExportKind::PointCloudPly); });
    exportObj->SetOnClicked([&]() { startExport(ExportKind::MeshObj); });
    exportTum->SetOnClicked([&]() { startExport(ExportKind::TrajectoryTum); });
    exportJson->SetOnClicked([&]() { startExport(ExportKind::ReportJson); });

    threshold->SetOnValueChanged([thresholdValue](double value) {
        thresholdValue->SetText(fmt2(value).c_str());
    });

    pointSize->SetOnValueChanged([&](double value) {
        layers[kLayerCloud].material.point_size = static_cast<float>(value);
        if (haveData) rebuildScene();
        char buf[16];
        std::snprintf(buf, sizeof(buf), "%.1f", value);
        pointSizeValue->SetText(buf);
    });

    // Outliner: Scene -> layers. Each cell mirrors its Display checkbox.
    auto outlinerScene = outliner->AddTextItem(outliner->GetRootItem(), "Scene");
    for (int i = 0; i < kLayerCount; ++i) {
        layers[i].outliner = std::make_shared<gui::CheckableTextTreeCell>(
                layers[i].label, layers[i].display->IsChecked(),
                [&, i](bool checked) {
                    layers[i].display->SetChecked(checked);
                    rebuildScene();
                });
        outliner->AddItem(outlinerScene, layers[i].outliner);

        layers[i].display->SetOnChecked([&, i](bool checked) {
            if (layers[i].outliner) {
                layers[i].outliner->GetCheckbox()->SetChecked(checked);
            }
            rebuildScene();
        });
    }

    axesCheck->SetOnChecked([sceneRenderer](bool on) {
        sceneRenderer->ShowAxes(on);
    });

    // World partition tile bookkeeping.
    auto updateTileInfo = [&]() {
        int loaded = 0;
        for (auto& tile : tiles) loaded += tile->IsChecked() ? 1 : 0;
        const std::string text = "Loaded " + std::to_string(loaded) + " / " +
                                 std::to_string(tiles.size()) + " tiles";
        tileInfo->SetText(text.c_str());
    };
    for (auto& tile : tiles) {
        tile->SetOnChecked([&](bool) { updateTileInfo(); });
    }
    loadAll->SetOnClicked([&]() {
        for (auto& tile : tiles) tile->SetChecked(true);
        updateTileInfo();
    });
    unloadAll->SetOnClicked([&]() {
        for (auto& tile : tiles) tile->SetChecked(false);
        updateTileInfo();
    });
    updateTileInfo();

    // Event graph seed nodes.
    appendGraphNode("On Run");
    appendGraphNode("Capture frame");
    appendGraphNode("Update map");
    appendGraphNode("Publish snapshot");
    addNode->SetOnClicked([&]() {
        ++nodeCount;
        appendGraphNode("Node " + std::to_string(nodeCount));
    });

    // Poll the runner on the UI tick; latest snapshot wins. Join is deferred
    // to a later tick so the UI thread never deadlocks on the worker. Window
    // validity (minimization) is detected here via beginFrame.
    window->SetOnTickEvent([&]() -> bool {
        controller.tick();
        return true;
    });

    // Release every strong reference that reaches the renderer/scene while the
    // engine is still alive. Application destroys its engine when Run() ends,
    // so keeping the window/scene alive past that point can crash Filament with
    // "destroying MaterialInstance ... still in use by Renderable".
    window->SetOnClose([&]() {
        runner.stop();
        if (exportWorker.joinable()) exportWorker.join();
        ioService.stop();

        // 1. Remove every renderable, including the background and axes.
        if (sceneRenderer) {
            sceneRenderer->ClearGeometry();
        }

        // 2. Detach the scene from the widget and drop the scene owner.
        if (scene) {
            scene->SetScene(nullptr);
        }
        scene.reset();
        sceneRenderer.reset();

        // 3. Drop geometry/material records that could keep resources alive.
        cloudGeom.reset();
        meshGeom.reset();
        pathGeom.reset();
        for (auto& layer : layers) {
            layer.geometry = nullptr;
        }
        root.reset();

        // 4. Destroy the Window/FilamentRenderer before Application destroys
        //    the Filament engine at the end of Run().
        window.reset();

        return true;
    });

    // Initial state.
    rebuildScene();
    resetView();
    setState(AppState::Idle, "Ready  ·  press Run to start");
    refreshActions();

    app.AddWindow(window);
    app.Run();
    return 0;
}
