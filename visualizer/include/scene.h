#ifndef QUADRUPED_VISUALIZER_SCENE_H
#define QUADRUPED_VISUALIZER_SCENE_H

// What the visualizer draws (Scene) and the window that draws it (Visualizer).
//
// This header deliberately knows nothing about the robot model: raylib defines a
// global `struct Model` that clashes with our `namespace Model`, so visualizer.cpp
// (which includes raylib) must only see this file. The model -> Scene conversion
// lives in visualizer.h.
//
// Controls:  SPACE pause/resume   R reset   1/2/3 plot q/qdot/tau
//            drag orbit           wheel zoom

#include <Eigen/Dense>
#include "sim.h"   // Utils::SimLog (Eigen only, safe next to raylib)

#include <deque>
#include <string>
#include <vector>

namespace Visualizer {

// ---------------------------------------------------------------- Scene ----

struct Box {                        // one rigid body, drawn as its bounding box
    std::string     name;
    Eigen::Matrix4d world_T_box;    // pose of the box centre (body COM frame)
    Eigen::Vector3d size;           // full side lengths, in the box frame
};

struct Contact {
    Eigen::Vector3d position;       // world frame
    bool            touching;       // below the ground plane
};

struct JointValue {
    std::string name;
    double q, qdot, tau;
};

struct Scene {
    double time = 0.0;
    int    step = 0;
    bool   finished = false;
    double ground_height = 0.0;

    std::vector<Box>             boxes;
    std::vector<Eigen::Vector3d> joint_origins;   // world positions, root -> tip
    std::vector<Contact>         contacts;
    std::vector<JointValue>      joints;          // actuated joints only
};

// ----------------------------------------------------------- Visualizer ----

struct Commands {
    bool paused          = false;
    bool reset_requested = false;
};

class Visualizer {
public:
    bool init(const std::string& title = "Quadruped", int width = 1600, int height = 900);
    bool shouldClose() const;
    Commands draw(const Scene& scene);   // draws one frame, returns user commands

    // Render every q in the log (one subplot each) to a PNG. Needs an open window,
    // so call it before close(), e.g. right after the main loop ends.
    bool savePlot(const Utils::SimLog& log, const std::string& png_path) const;

    void close();
    ~Visualizer() { close(); }

private:
    // camera orbit around the robot (angles in radians, distance in metres)
    double yaw_ = 0.6, pitch_ = 0.35, distance_ = 2.5;

    bool paused_ = false;
    int  plot_signal_ = 0;               // 0 = q, 1 = qdot, 2 = tau
    bool open_ = false;

    // plot history: one sample per new sim time, newest at the back
    struct Sample { double t; std::vector<double> q, qdot, tau; };
    std::deque<Sample> history_;
    static constexpr double kPlotWindow = 10.0;   // seconds shown in the plots

    void handleInput(Commands& commands);
    void record(const Scene& scene);
    void drawWorld(const Scene& scene) const;
    void drawPanel(const Scene& scene) const;
    void drawPlots(const Scene& scene) const;
};

}  // namespace Visualizer

#endif
