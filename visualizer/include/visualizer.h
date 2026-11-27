#ifndef QUADRUPED_VISUALIZER_H
#define QUADRUPED_VISUALIZER_H

// 3D visualizer built on raylib, in two halves:
//   1. makeScene(state, robot) : robot model + state -> Scene   (this file, Eigen only)
//   2. Visualizer::draw(scene) : Scene -> pixels + key/mouse     (visualizer.cpp, raylib)
// See scene.h for the Scene types and the controls.

#include "scene.h"
#include "model.h"
#include "sim.h"

namespace Visualizer {

// Walk the chain root -> last body, place every body and contact point in the world.
template<typename RobotType>
Scene makeScene(const Utils::SimState& state, const RobotType& robot,
                double ground_height = 0.0) {
    Scene scene;
    scene.time          = state.t;
    scene.step          = state.step;
    scene.ground_height = ground_height;

    std::vector<int> chain;
    Model::rootToSiteChain(robot, chain);

    Eigen::Matrix4d world_T_joint = Eigen::Matrix4d::Identity();
    for (int joint_id : chain) {
        Model::Joint joint = robot.joints.at(joint_id);   // copy: update() writes into it
        joint.update(state.q);
        world_T_joint = world_T_joint * joint.T_curr;
        scene.joint_origins.push_back(world_T_joint.topRightCorner<3,1>());

        const Model::Body& body = robot.bodies.at(joint.child_body_id);
        const Eigen::Matrix4d world_T_body = world_T_joint * body.joint_T_body;
        scene.boxes.push_back({body.name, world_T_body, body.bb_dim});

        for (const Model::ContactPoint& pt : body.contact_pts) {
            const Eigen::Vector3d p =
                (world_T_body * pt.pos.homogeneous()).head<3>();
            scene.contacts.push_back({p, p.z() < ground_height});
        }

        if (joint.type == Model::JointType::Free) continue;
        for (int i = 0; i < joint.DOF; ++i) {
            const int qk = joint.q_idx + i;     // q layout
            const int vk = joint.dof_idx[i];    // v layout (qdot, tau)
            const std::string name = joint.DOF == 1
                ? joint.name : joint.name + "[" + std::to_string(i) + "]";
            scene.joints.push_back({name, state.q[qk], state.qdot[vk], state.tau[vk]});
        }
    }
    return scene;
}

// A label for every entry of q, for plots and CSV headers.
// 1-DOF joints use the joint name ("knee"); a Free joint gives
// "hip.x hip.y hip.z hip.qw hip.qx hip.qy hip.qz"; other multi-DOF joints add the
// axis read from the screw axis ([w; v]): "j.x" for translation, "j.rz" for rotation.
template<typename RobotType>
std::vector<std::string> coordinateNames(const RobotType& robot) {
    std::vector<std::string> names(robot.nq);
    for (int k = 0; k < robot.nq; ++k) names[k] = "q[" + std::to_string(k) + "]";

    const char* axis[] = {"x", "y", "z"};
    const char* free_names[] = {"x", "y", "z", "qw", "qx", "qy", "qz"};
    for (const auto& [id, joint] : robot.joints) {
        if (joint.type == Model::JointType::Free) {
            for (int i = 0; i < 7; ++i)
                names[joint.q_idx + i] = joint.name + "." + free_names[i];
            continue;
        }
        for (int i = 0; i < joint.DOF; ++i) {
            std::string name = joint.name;
            if (joint.DOF > 1) {
                const Eigen::VectorXd s = joint.screw_axis.col(i);
                const bool rotation = s.head<3>().norm() > 1e-9;
                Eigen::Index a;
                (rotation ? s.head<3>() : s.tail<3>()).cwiseAbs().maxCoeff(&a);
                name += std::string(".") + (rotation ? "r" : "") + axis[a];
            }
            names[joint.q_idx + i] = name;
        }
    }
    return names;
}

}  // namespace Visualizer

#endif
