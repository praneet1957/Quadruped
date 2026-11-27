#include "scene.h"   // not visualizer.h: raylib's `struct Model` clashes with namespace Model

#include "raylib.h"
#include "rlgl.h"

#include <algorithm>
#include <cmath>

namespace Visualizer {
namespace {

// Our world is z-up, raylib is y-up.  World (x, y, z)  ->  raylib (x, z, -y).
Vector3 toRay(const Eigen::Vector3d& p) {
    return {float(p.x()), float(p.z()), float(-p.y())};
}

// Column-major 4x4 for rlMultMatrixf:  C * world_T_box, with C the axis swap above.
void pushPose(const Eigen::Matrix4d& world_T_box) {
    Eigen::Matrix4d C = Eigen::Matrix4d::Zero();
    C(0,0) = 1;  C(1,2) = 1;  C(2,1) = -1;  C(3,3) = 1;
    const Eigen::Matrix4f M = (C * world_T_box).cast<float>();   // Eigen is column-major
    rlPushMatrix();
    rlMultMatrixf(M.data());
}

const Color kBodyColors[] = {
    {70, 130, 180, 200}, {60, 179, 113, 200}, {218, 165, 32, 200}, {199, 21, 133, 200}};
const Color kPlotColor = {30, 144, 255, 255};
const char* kSignalNames[] = {"q [rad]", "qdot [rad/s]", "tau [Nm]"};

// One time series in a box: title, auto-scaled y range, time range, zero line.
// Shared by the live plots and the PNG saved on exit.
void plotSeries(Rectangle box, const std::vector<double>& t,
                const std::vector<double>& v, const char* title) {
    DrawRectangleRec(box, {255, 255, 255, 230});
    DrawRectangleLinesEx(box, 1.0f, LIGHTGRAY);
    DrawText(title, int(box.x) + 8, int(box.y) + 4, 16, BLACK);
    if (t.size() < 2) return;

    double lo = *std::min_element(v.begin(), v.end());
    double hi = *std::max_element(v.begin(), v.end());
    if (hi - lo < 1e-6) { lo -= 0.5; hi += 0.5; }   // flat signal: give it some room
    const double t0 = t.front(), t1 = std::max(t.back(), t.front() + 1e-9);

    // plot area inside the box, leaving margins for the labels
    const float px = box.x + 55, py = box.y + 24, pw = box.width - 65, ph = box.height - 44;
    auto toPixel = [&](double tt, double vv) {
        return Vector2{float(px + (tt - t0) / (t1 - t0) * pw),
                       float(py + (hi - vv) / (hi - lo) * ph)};
    };

    if (lo < 0 && hi > 0) DrawLineV(toPixel(t0, 0), toPixel(t1, 0), LIGHTGRAY);   // zero line

    // long logs: skip samples so we draw about two points per pixel
    const std::size_t stride = std::max<std::size_t>(1, t.size() / std::size_t(2 * pw));
    Vector2 prev = toPixel(t[0], v[0]);
    for (std::size_t k = stride; k < t.size() + stride - 1; k += stride) {
        const std::size_t i = std::min(k, t.size() - 1);
        const Vector2 cur = toPixel(t[i], v[i]);
        DrawLineEx(prev, cur, 2.0f, kPlotColor);
        prev = cur;
    }

    DrawText(TextFormat("%+.3f", hi), int(box.x) + 4, int(py) - 4, 12, DARKGRAY);
    DrawText(TextFormat("%+.3f", lo), int(box.x) + 4, int(py + ph) - 8, 12, DARKGRAY);
    DrawText(TextFormat("%.2f s", t0), int(px), int(py + ph) + 6, 12, GRAY);
    DrawText(TextFormat("%.2f s", t1), int(px + pw) - 40, int(py + ph) + 6, 12, GRAY);
}

}  // namespace

// ------------------------------------------------------------ lifecycle ----

bool Visualizer::init(const std::string& title, int width, int height) {
    SetTraceLogLevel(LOG_WARNING);
    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE | FLAG_VSYNC_HINT);
    InitWindow(width, height, title.c_str());
    open_ = IsWindowReady();
    if (open_) SetTargetFPS(60);
    return open_;
}

bool Visualizer::shouldClose() const { return !open_ || WindowShouldClose(); }

void Visualizer::close() {
    if (open_) CloseWindow();
    open_ = false;
}

// ---------------------------------------------------------------- frame ----

Commands Visualizer::draw(const Scene& scene) {
    Commands commands;
    handleInput(commands);
    if (commands.reset_requested) history_.clear();
    record(scene);

    BeginDrawing();
    ClearBackground({245, 245, 245, 255});
    drawWorld(scene);
    drawPanel(scene);
    drawPlots(scene);
    EndDrawing();

    commands.paused = paused_;
    return commands;
}

void Visualizer::handleInput(Commands& commands) {
    if (IsKeyPressed(KEY_SPACE)) paused_ = !paused_;
    if (IsKeyPressed(KEY_R))     commands.reset_requested = true;
    if (IsKeyPressed(KEY_ONE))   plot_signal_ = 0;
    if (IsKeyPressed(KEY_TWO))   plot_signal_ = 1;
    if (IsKeyPressed(KEY_THREE)) plot_signal_ = 2;

    // orbit with left or right drag, zoom with the wheel
    if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) || IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
        const Vector2 d = GetMouseDelta();
        yaw_   += 0.005 * d.x;
        pitch_  = std::clamp(pitch_ + 0.005 * d.y, -1.5, 1.5);
    }
    distance_ = std::clamp(distance_ * (1.0 - 0.1 * GetMouseWheelMove()), 0.3, 20.0);
}

// Keep one sample per new sim time; a jump back in time means the sim was reset.
void Visualizer::record(const Scene& scene) {
    if (!history_.empty() && scene.time < history_.back().t) history_.clear();
    if (!history_.empty() && scene.time == history_.back().t) return;

    Sample s{scene.time, {}, {}, {}};
    for (const JointValue& j : scene.joints) {
        s.q.push_back(j.q);
        s.qdot.push_back(j.qdot);
        s.tau.push_back(j.tau);
    }
    history_.push_back(std::move(s));
    while (history_.front().t < scene.time - kPlotWindow) history_.pop_front();
}

// --------------------------------------------------------------- 3D view ----

void Visualizer::drawWorld(const Scene& scene) const {
    // camera orbits the robot base
    const Vector3 target = scene.boxes.empty()
        ? Vector3{0, 0, 0} : toRay(scene.boxes.front().world_T_box.topRightCorner<3,1>());
    Camera3D camera{};
    camera.target   = target;
    camera.position = {
        target.x + float(distance_ * std::cos(pitch_) * std::cos(yaw_)),
        target.y + float(distance_ * std::sin(pitch_)),
        target.z + float(distance_ * std::cos(pitch_) * std::sin(yaw_))};
    camera.up         = {0, 1, 0};
    camera.fovy       = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    BeginMode3D(camera);

    // ground plane + grid at z = ground_height
    rlPushMatrix();
    rlTranslatef(0, float(scene.ground_height), 0);
    DrawPlane({0, 0, 0}, {20, 20}, {225, 225, 225, 255});
    DrawGrid(80, 0.25f);
    rlPopMatrix();

    // world axes: x red, y green, z blue
    DrawLine3D(toRay({0, 0, 0}), toRay({0.3, 0, 0}), RED);
    DrawLine3D(toRay({0, 0, 0}), toRay({0, 0.3, 0}), GREEN);
    DrawLine3D(toRay({0, 0, 0}), toRay({0, 0, 0.3}), BLUE);

    // bodies as boxes in their own frame
    for (std::size_t i = 0; i < scene.boxes.size(); ++i) {
        const Box& b = scene.boxes[i];
        pushPose(b.world_T_box);
        const float sx = float(b.size.x()), sy = float(b.size.y()), sz = float(b.size.z());
        DrawCube({0, 0, 0}, sx, sy, sz, kBodyColors[i % 4]);
        DrawCubeWires({0, 0, 0}, sx, sy, sz, DARKGRAY);
        rlPopMatrix();
    }

    // joints and the links between them
    for (std::size_t i = 0; i < scene.joint_origins.size(); ++i) {
        DrawSphere(toRay(scene.joint_origins[i]), 0.015f, ORANGE);
        if (i > 0)
            DrawLine3D(toRay(scene.joint_origins[i - 1]), toRay(scene.joint_origins[i]), BLACK);
    }

    // contact points: red while touching the ground
    for (const Contact& c : scene.contacts)
        DrawSphere(toRay(c.position), 0.01f, c.touching ? RED : GRAY);

    EndMode3D();
}

// ------------------------------------------------------------ 2D overlay ----

void Visualizer::drawPanel(const Scene& scene) const {
    const int x = 15;
    int y = 15;
    DrawRectangle(5, 5, 420, 120 + 24 * int(scene.joints.size()), {255, 255, 255, 220});

    const char* status = scene.finished ? "FINISHED" : (paused_ ? "PAUSED" : "RUNNING");
    DrawText(TextFormat("t = %.3f s   step %d   %s", scene.time, scene.step, status),
             x, y, 20, BLACK);
    y += 28;
    DrawText("SPACE pause   R reset   1/2/3 plot   drag orbit   wheel zoom",
             x, y, 14, DARKGRAY);
    y += 30;

    DrawText("joint", x, y, 18, DARKGRAY);
    DrawText("q", x + 140, y, 18, DARKGRAY);
    DrawText("qdot", x + 230, y, 18, DARKGRAY);
    DrawText("tau", x + 320, y, 18, DARKGRAY);
    y += 26;
    for (const JointValue& j : scene.joints) {
        DrawText(j.name.c_str(), x, y, 18, BLACK);
        DrawText(TextFormat("%+.3f", j.q),    x + 140, y, 18, BLACK);
        DrawText(TextFormat("%+.3f", j.qdot), x + 230, y, 18, BLACK);
        DrawText(TextFormat("%+.2f", j.tau),  x + 320, y, 18, BLACK);
        y += 24;
    }
}

// One small plot per joint, stacked on the right, of the selected signal.
void Visualizer::drawPlots(const Scene& scene) const {
    const int n = int(scene.joints.size());
    if (n == 0 || history_.size() < 2) return;

    const float w = 420, h = 150, gap = 10;
    const float x0 = float(GetScreenWidth()) - w - 10;

    std::vector<double> t, v;
    for (const Sample& s : history_) t.push_back(s.t);

    for (int j = 0; j < n; ++j) {
        v.clear();
        for (const Sample& s : history_) {
            const std::vector<double>& signal =
                plot_signal_ == 0 ? s.q : plot_signal_ == 1 ? s.qdot : s.tau;
            v.push_back(j < int(signal.size()) ? signal[j] : 0.0);
        }
        const Rectangle box{x0, 10 + j * (h + gap), w, h};
        plotSeries(box, t, v,
                   TextFormat("%s  %s", scene.joints[j].name.c_str(), kSignalNames[plot_signal_]));
    }
}

// --------------------------------------------------------- PNG on exit ----

bool Visualizer::savePlot(const Utils::SimLog& log, const std::string& png_path) const {
    if (!open_ || log.t.size() < 2) return false;

    const int n = int(log.q.front().size());
    const int cols = 2, rows = (n + cols - 1) / cols;
    const int cell_w = 700, cell_h = 220, pad = 10, header = 40;
    const int width  = cols * cell_w + (cols + 1) * pad;
    const int height = header + rows * (cell_h + pad) + pad;

    // draw into an off-screen texture instead of the window
    RenderTexture2D target = LoadRenderTexture(width, height);
    if (!IsRenderTextureValid(target)) return false;

    BeginTextureMode(target);
    ClearBackground(RAYWHITE);
    DrawText(TextFormat("Generalized coordinates q   t = %.2f .. %.2f s   (%d samples)",
                        log.t.front(), log.t.back(), int(log.t.size())),
             pad, 12, 20, BLACK);

    std::vector<double> v(log.t.size());
    for (int i = 0; i < n; ++i) {
        for (std::size_t k = 0; k < log.t.size(); ++k) v[k] = log.q[k][i];
        const std::string name =
            i < int(log.names.size()) ? log.names[i] : "q[" + std::to_string(i) + "]";
        const Rectangle box{float(pad + (i % cols) * (cell_w + pad)),
                            float(header + (i / cols) * (cell_h + pad)),
                            float(cell_w), float(cell_h)};
        plotSeries(box, log.t, v, name.c_str());
    }
    EndTextureMode();

    // OpenGL textures are stored bottom-up, so flip before saving
    Image image = LoadImageFromTexture(target.texture);
    ImageFlipVertical(&image);
    const bool ok = ExportImage(image, png_path.c_str());
    UnloadImage(image);
    UnloadRenderTexture(target);
    return ok;
}

}  // namespace Visualizer
