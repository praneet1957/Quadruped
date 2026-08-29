#ifndef QUADRUPED_VISUALIZER_H
#define QUADRUPED_VISUALIZER_H

#include "model.h"
#include "sim.h"

#include <memory>
#include <string>
#include <vector>

namespace Visualizer {

struct PlanarPoint { double x = 0.0; double z = 0.0; };
struct PlanarSegment { PlanarPoint start; PlanarPoint end; };

struct PlanarBody {
    std::string name;
    std::vector<PlanarPoint> outline;
};

struct JointTelemetry {
    std::string name;
    double position = 0.0;
    double velocity = 0.0;
    double torque = 0.0;
    double minimum = 0.0;
    double maximum = 0.0;
};

struct Frame {
    std::string robot_name;
    double time = 0.0;
    int step = 0;
    double base_height = 0.0;
    bool simulation_finished = false;
    bool fixed_base_pose = false;
    std::vector<PlanarBody> bodies;
    std::vector<PlanarSegment> links;
    std::vector<PlanarPoint> joints;
    std::vector<PlanarPoint> contacts;
    std::vector<JointTelemetry> telemetry;
};

struct Commands {
    bool paused = false;
    bool reset_requested = false;
};

class Visualizer {
public:
    struct Config {
        std::string title = "Quadruped - Planar Leg";
        int width = 1600;
        int height = 900;
        bool vsync = true;
    };

    Visualizer();
    ~Visualizer();
    Visualizer(const Visualizer&) = delete;
    Visualizer& operator=(const Visualizer&) = delete;
    Visualizer(Visualizer&&) noexcept;
    Visualizer& operator=(Visualizer&&) noexcept;

    bool init();
    bool init(const Config& config);
    void shutdown();
    bool shouldClose() const;
    Commands render(const Frame& frame);

    template<int DOF>
    Commands render(const Utils::SimState& state,
                    const Model::Robot<DOF>& robot);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

namespace Detail {
template<int DOF>
Frame makeFrame(const Utils::SimState& state,
                const Model::Robot<DOF>& robot);

template<int DOF>
Frame makeFrame(const Utils::SimState& state,
                const Model::Robot<DOF>& robot,
                const Eigen::VectorXd& fixed_base_q);
}  // namespace Detail

}  // namespace Visualizer

#include "../src/visualizer.hpp"
#endif
