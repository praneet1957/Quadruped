#include "visualizer.h"

#include "imgui.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <unordered_map>
#include <utility>
#include <vector>

namespace Visualizer {

struct Visualizer::Impl {
    struct JointHistory {
        std::vector<float> time;
        std::vector<float> position;
        std::vector<float> velocity;
    };

    GLFWwindow* window = nullptr;
    bool glfw_initialized = false;
    bool imgui_initialized = false;
    bool paused = false;
    int last_recorded_step = -1;
    std::unordered_map<std::string, JointHistory> histories;
};

namespace {

void glfwErrorCallback(int error, const char* description) {
    std::fprintf(stderr, "GLFW error %d: %s\n", error, description);
}

ImVec2 project(const PlanarPoint& point, const ImVec2& origin,
               const ImVec2& size, double min_x, double max_x,
               double min_z, double max_z) {
    const float x = static_cast<float>((point.x - min_x) / (max_x - min_x));
    const float z = static_cast<float>((point.z - min_z) / (max_z - min_z));
    return {origin.x + x * size.x, origin.y + (1.0F - z) * size.y};
}

void drawPlanarLeg(const Frame& frame) {
    ImGui::SetNextWindowSize(ImVec2(950.0F, 820.0F), ImGuiCond_FirstUseEver);
    ImGui::Begin("Planar leg");
    ImGui::TextUnformatted(
        frame.fixed_base_pose ? "Fixed initial-base world view (x-z)"
                              : "World view with edge tracking (x-z)");
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    ImVec2 size = ImGui::GetContentRegionAvail();
    size.x = std::max(size.x, 100.0F);
    size.y = std::max(size.y, 100.0F);

    ImDrawList* draw_list = ImGui::GetWindowDrawList();
    draw_list->AddRectFilled(origin, {origin.x + size.x, origin.y + size.y},
                             IM_COL32(24, 28, 36, 255));

    // Keep the initial camera fixed so motion is apparent, then pan only when
    // the base enters the outer one-metre margin. This prevents a free-falling
    // robot from leaving the viewport without pinning it to the screen centre.
    constexpr double base_min_x = -3.0;
    constexpr double base_max_x =  3.0;
    constexpr double base_min_z = -4.0;
    constexpr double base_max_z =  2.5;
    constexpr double margin = 1.0;

    const double base_x =
        frame.joints.empty() ? 0.0 : frame.joints.front().x;
    const double shift_x =
        base_x < base_min_x + margin
            ? base_x - (base_min_x + margin)
            : (base_x > base_max_x - margin
                ? base_x - (base_max_x - margin) : 0.0);
    const double shift_z =
        frame.base_height < base_min_z + margin
            ? frame.base_height - (base_min_z + margin)
            : (frame.base_height > base_max_z - margin
                ? frame.base_height - (base_max_z - margin) : 0.0);

    const double min_x = base_min_x + shift_x;
    const double max_x = base_max_x + shift_x;
    const double min_z = base_min_z + shift_z;
    const double max_z = base_max_z + shift_z;

    if (min_z <= 0.0 && max_z >= 0.0) {
        draw_list->AddLine(
            project({min_x, 0.0}, origin, size, min_x, max_x, min_z, max_z),
            project({max_x, 0.0}, origin, size, min_x, max_x, min_z, max_z),
            IM_COL32(110, 115, 125, 255), 2.0F);
    }
    for (const auto& body : frame.bodies) {
        if (body.outline.size() < 3) continue;
        std::vector<ImVec2> polygon;
        polygon.reserve(body.outline.size());
        for (const auto& point : body.outline) {
            polygon.push_back(project(point, origin, size,
                                      min_x, max_x, min_z, max_z));
        }
        const bool is_foot = body.name == "foot";
        const ImU32 fill = is_foot
            ? IM_COL32(85, 190, 115, 220)
            : IM_COL32(45, 105, 175, 220);
        draw_list->AddConvexPolyFilled(polygon.data(),
                                       static_cast<int>(polygon.size()), fill);
        draw_list->AddPolyline(polygon.data(), static_cast<int>(polygon.size()),
                               IM_COL32(180, 215, 255, 255),
                               ImDrawFlags_Closed, 2.0F);
    }
    for (const auto& link : frame.links) {
        draw_list->AddLine(
            project(link.start, origin, size, min_x, max_x, min_z, max_z),
            project(link.end, origin, size, min_x, max_x, min_z, max_z),
            IM_COL32(74, 163, 255, 255), 8.0F);
    }
    for (const auto& joint : frame.joints) {
        draw_list->AddCircleFilled(
            project(joint, origin, size, min_x, max_x, min_z, max_z),
            7.0F, IM_COL32(255, 195, 64, 255));
    }
    for (const auto& contact : frame.contacts) {
        draw_list->AddCircleFilled(
            project(contact, origin, size, min_x, max_x, min_z, max_z),
            5.0F, IM_COL32(80, 220, 120, 255));
    }
    ImGui::InvisibleButton("planar_canvas", size);
    ImGui::End();
}

void drawTelemetry(const Frame& frame, bool& paused, bool& reset_requested) {
    ImGui::Begin("Simulation");
    ImGui::Text("Robot: %s", frame.robot_name.c_str());
    ImGui::Text("Time: %.3f s", frame.time);
    ImGui::Text("Step: %d", frame.step);
    ImGui::Text("Base height: %.3f m", frame.base_height);
    if (frame.simulation_finished) {
        ImGui::TextColored(ImVec4(0.35F, 0.9F, 0.45F, 1.0F),
                           "Simulation complete - full history is shown below");
    }
    if (ImGui::Button(paused ? "Resume" : "Pause")) paused = !paused;
    ImGui::SameLine();
    if (ImGui::Button("Reset")) reset_requested = true;

    ImGui::SeparatorText("Actuated joints");
    if (ImGui::BeginTable("joint_telemetry", 4,
                          ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg)) {
        ImGui::TableSetupColumn("Joint");
        ImGui::TableSetupColumn("q [rad]");
        ImGui::TableSetupColumn("qdot [rad/s]");
        ImGui::TableSetupColumn("tau [Nm]");
        ImGui::TableHeadersRow();
        for (const auto& joint : frame.telemetry) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            ImGui::TextUnformatted(joint.name.c_str());
            ImGui::TableSetColumnIndex(1);
            ImGui::Text("%.3f", joint.position);
            if (std::isfinite(joint.minimum) && std::isfinite(joint.maximum) &&
                joint.maximum > joint.minimum) {
                const float fraction = static_cast<float>(std::clamp(
                    (joint.position - joint.minimum) /
                        (joint.maximum - joint.minimum), 0.0, 1.0));
                ImGui::ProgressBar(fraction, {-1.0F, 3.0F}, "");
            }
            ImGui::TableSetColumnIndex(2);
            ImGui::Text("%.3f", joint.velocity);
            ImGui::TableSetColumnIndex(3);
            ImGui::Text("%.3f", joint.torque);
        }
        ImGui::EndTable();
    }
    ImGui::End();
}

template<typename ImplType>
void recordHistory(const Frame& frame, ImplType& impl) {
    if (frame.step < impl.last_recorded_step) {
        impl.histories.clear();
        impl.last_recorded_step = -1;
    }
    if (frame.step == impl.last_recorded_step) return;

    for (const auto& joint : frame.telemetry) {
        auto& history = impl.histories[joint.name];
        history.time.push_back(static_cast<float>(frame.time));
        history.position.push_back(static_cast<float>(joint.position));
        history.velocity.push_back(static_cast<float>(joint.velocity));
    }
    impl.last_recorded_step = frame.step;
}

void drawTimePlot(const char* id, const std::vector<float>& time,
                  const std::vector<float>& values, const char* y_label) {
    constexpr float left_margin = 62.0F;
    constexpr float right_margin = 12.0F;
    constexpr float top_margin = 22.0F;
    constexpr float bottom_margin = 34.0F;
    constexpr int grid_divisions = 4;

    ImGui::PushID(id);
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const ImVec2 available = ImGui::GetContentRegionAvail();
    const ImVec2 total_size(std::max(available.x, 300.0F), 210.0F);
    const ImVec2 plot_min(origin.x + left_margin, origin.y + top_margin);
    const ImVec2 plot_max(origin.x + total_size.x - right_margin,
                          origin.y + total_size.y - bottom_margin);
    ImDrawList* draw_list = ImGui::GetWindowDrawList();

    draw_list->AddRectFilled(plot_min, plot_max, IM_COL32(24, 28, 36, 255));

    float min_time = time.empty() ? 0.0F : time.front();
    float max_time = time.empty() ? 1.0F : time.back();
    if (max_time - min_time < 1.0e-6F) max_time = min_time + 1.0F;

    float min_value = -1.0F;
    float max_value = 1.0F;
    if (!values.empty()) {
        const auto bounds = std::minmax_element(values.begin(), values.end());
        min_value = *bounds.first;
        max_value = *bounds.second;
        if (max_value - min_value < 1.0e-5F) {
            const float padding = std::max(0.1F, std::abs(min_value) * 0.1F);
            min_value -= padding;
            max_value += padding;
        } else {
            const float padding = (max_value - min_value) * 0.1F;
            min_value -= padding;
            max_value += padding;
        }
    }

    char label[64];
    for (int division = 0; division <= grid_divisions; ++division) {
        const float fraction = static_cast<float>(division) / grid_divisions;
        const float x = plot_min.x + fraction * (plot_max.x - plot_min.x);
        const float y = plot_max.y - fraction * (plot_max.y - plot_min.y);
        draw_list->AddLine({x, plot_min.y}, {x, plot_max.y},
                           IM_COL32(70, 75, 85, 150));
        draw_list->AddLine({plot_min.x, y}, {plot_max.x, y},
                           IM_COL32(70, 75, 85, 150));

        std::snprintf(label, sizeof(label), "%.2f",
                      min_time + fraction * (max_time - min_time));
        const ImVec2 x_size = ImGui::CalcTextSize(label);
        draw_list->AddText({x - x_size.x * 0.5F, plot_max.y + 5.0F},
                           IM_COL32(190, 195, 205, 255), label);

        std::snprintf(label, sizeof(label), "%.3f",
                      min_value + fraction * (max_value - min_value));
        const ImVec2 y_size = ImGui::CalcTextSize(label);
        draw_list->AddText({plot_min.x - y_size.x - 6.0F,
                            y - y_size.y * 0.5F},
                           IM_COL32(190, 195, 205, 255), label);
    }

    draw_list->AddText({plot_min.x, origin.y}, IM_COL32(230, 230, 235, 255),
                       y_label);
    const char* x_label = "time [s]";
    const ImVec2 x_label_size = ImGui::CalcTextSize(x_label);
    draw_list->AddText({(plot_min.x + plot_max.x - x_label_size.x) * 0.5F,
                        plot_max.y + 20.0F},
                       IM_COL32(230, 230, 235, 255), x_label);

    if (values.size() > 1 && time.size() == values.size()) {
        std::vector<ImVec2> points;
        points.reserve(values.size());
        for (std::size_t index = 0; index < values.size(); ++index) {
            const float x_fraction =
                (time[index] - min_time) / (max_time - min_time);
            const float y_fraction =
                (values[index] - min_value) / (max_value - min_value);
            points.push_back({
                plot_min.x + x_fraction * (plot_max.x - plot_min.x),
                plot_max.y - y_fraction * (plot_max.y - plot_min.y),
            });
        }
        draw_list->AddPolyline(points.data(), static_cast<int>(points.size()),
                               IM_COL32(255, 195, 64, 255), 0, 2.0F);
    }

    ImGui::InvisibleButton("plot", total_size);
    ImGui::PopID();
}

template<typename ImplType>
void drawJointPlots(const Frame& frame, const ImplType& impl) {
    ImGui::Begin("Joint plots");
    ImGui::TextUnformatted("Complete rendered simulation history");

    if (ImGui::BeginTabBar("joint_plot_tabs")) {
        for (const auto& joint : frame.telemetry) {
            const auto history_it = impl.histories.find(joint.name);
            if (history_it == impl.histories.end()) continue;
            const auto& history = history_it->second;

            if (ImGui::BeginTabItem(joint.name.c_str())) {
                drawTimePlot("position", history.time, history.position,
                             "q [rad]");
                drawTimePlot("velocity", history.time, history.velocity,
                             "qdot [rad/s]");
                ImGui::Text("Latest: q = %.4f rad, qdot = %.4f rad/s",
                            joint.position, joint.velocity);
                ImGui::EndTabItem();
            }
        }
        ImGui::EndTabBar();
    }
    ImGui::End();
}

}  // namespace

Visualizer::Visualizer() : impl_(std::make_unique<Impl>()) {}
Visualizer::~Visualizer() { shutdown(); }
Visualizer::Visualizer(Visualizer&&) noexcept = default;
Visualizer& Visualizer::operator=(Visualizer&&) noexcept = default;

bool Visualizer::init() { return init(Config{}); }

bool Visualizer::init(const Config& config) {
    if (impl_->window != nullptr) return true;
    glfwSetErrorCallback(glfwErrorCallback);
    if (glfwInit() == GLFW_FALSE) return false;
    impl_->glfw_initialized = true;

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
    impl_->window = glfwCreateWindow(config.width, config.height,
                                     config.title.c_str(), nullptr, nullptr);
    if (impl_->window == nullptr) { shutdown(); return false; }

    glfwMakeContextCurrent(impl_->window);
    glfwSwapInterval(config.vsync ? 1 : 0);
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::StyleColorsDark();
    ImGui::GetIO().ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    if (!ImGui_ImplGlfw_InitForOpenGL(impl_->window, true) ||
        !ImGui_ImplOpenGL3_Init("#version 130")) {
        shutdown();
        return false;
    }
    impl_->imgui_initialized = true;
    return true;
}

void Visualizer::shutdown() {
    if (!impl_) return;
    if (impl_->imgui_initialized) {
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
        impl_->imgui_initialized = false;
    }
    if (impl_->window != nullptr) {
        glfwDestroyWindow(impl_->window);
        impl_->window = nullptr;
    }
    if (impl_->glfw_initialized) {
        glfwTerminate();
        impl_->glfw_initialized = false;
    }
}

bool Visualizer::shouldClose() const {
    return !impl_ || impl_->window == nullptr ||
           glfwWindowShouldClose(impl_->window) != 0;
}

Commands Visualizer::render(const Frame& frame) {
    Commands commands;
    if (!impl_ || impl_->window == nullptr || !impl_->imgui_initialized)
        return commands;

    glfwPollEvents();
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
    bool reset_requested = false;
    recordHistory(frame, *impl_);
    drawTelemetry(frame, impl_->paused, reset_requested);
    drawPlanarLeg(frame);
    drawJointPlots(frame, *impl_);

    ImGui::Render();
    int width = 0, height = 0;
    glfwGetFramebufferSize(impl_->window, &width, &height);
    glViewport(0, 0, width, height);
    glClearColor(0.08F, 0.09F, 0.12F, 1.0F);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    glfwSwapBuffers(impl_->window);

    commands.paused = impl_->paused;
    commands.reset_requested = reset_requested;
    return commands;
}

}  // namespace Visualizer
