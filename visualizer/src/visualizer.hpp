#include <algorithm>
#include <cmath>
#include <utility>

namespace Visualizer {
namespace Detail {

inline double cross(const PlanarPoint& origin, const PlanarPoint& a,
                    const PlanarPoint& b) {
    return (a.x - origin.x) * (b.z - origin.z) -
           (a.z - origin.z) * (b.x - origin.x);
}

inline std::vector<PlanarPoint> convexHull(std::vector<PlanarPoint> points) {
    std::sort(points.begin(), points.end(), [](const PlanarPoint& a,
                                               const PlanarPoint& b) {
        return a.x < b.x || (a.x == b.x && a.z < b.z);
    });
    points.erase(std::unique(points.begin(), points.end(),
        [](const PlanarPoint& a, const PlanarPoint& b) {
            return std::abs(a.x - b.x) < 1.0e-9 &&
                   std::abs(a.z - b.z) < 1.0e-9;
        }), points.end());
    if (points.size() < 3) return points;

    std::vector<PlanarPoint> hull;
    for (const auto& point : points) {
        while (hull.size() >= 2 &&
               cross(hull[hull.size() - 2], hull.back(), point) <= 0.0) {
            hull.pop_back();
        }
        hull.push_back(point);
    }
    const std::size_t lower_size = hull.size();
    for (auto it = points.rbegin() + 1; it != points.rend(); ++it) {
        while (hull.size() > lower_size &&
               cross(hull[hull.size() - 2], hull.back(), *it) <= 0.0) {
            hull.pop_back();
        }
        hull.push_back(*it);
    }
    hull.pop_back();
    return hull;
}

template<int DOF>
Frame makeFrameImpl(const Utils::SimState& state,
                    const Model::Robot<DOF>& robot,
                    const Eigen::VectorXd* fixed_base_q) {
    Frame frame;
    frame.robot_name = robot.name;
    frame.time = state.t;
    frame.step = state.step;

    Model::Site end_site;
    end_site.attached_body_id = robot.last_body_id;
    std::vector<int> chain;
    Model::rootToSiteChain(robot, chain, end_site);

    Eigen::Matrix4d world_T_joint = Eigen::Matrix4d::Identity();
    for (int joint_id : chain) {
        Model::Joint joint = robot.joints.at(joint_id);
        const Eigen::VectorXd& joint_q =
            joint.type == Model::JointType::Free && fixed_base_q != nullptr
                ? *fixed_base_q
                : state.q;
        joint.update(joint_q);
        world_T_joint *= joint.T_curr;

        const Eigen::Vector3d position =
            world_T_joint.topRightCorner<3, 1>();
        if (frame.joints.empty()) frame.base_height = position.z();
        frame.joints.push_back({position.x(), position.z()});
        if (frame.joints.size() > 1) {
            frame.links.push_back({frame.joints[frame.joints.size() - 2],
                                   frame.joints.back()});
        }

        const auto body = robot.bodies.find(joint.child_body_id);
        if (body != robot.bodies.end()) {
            const Eigen::Matrix4d world_T_body =
                world_T_joint * body->second.joint_T_body;

            std::vector<PlanarPoint> projected_corners;
            const Eigen::Vector3d half_size = body->second.bb_dim * 0.5;
            for (double x_sign : {-1.0, 1.0}) {
                for (double y_sign : {-1.0, 1.0}) {
                    for (double z_sign : {-1.0, 1.0}) {
                        const Eigen::Vector4d local(
                            x_sign * half_size.x(),
                            y_sign * half_size.y(),
                            z_sign * half_size.z(), 1.0);
                        const Eigen::Vector3d world =
                            (world_T_body * local).head<3>();
                        projected_corners.push_back({world.x(), world.z()});
                    }
                }
            }
            frame.bodies.push_back(
                {body->second.name, convexHull(std::move(projected_corners))});

            for (const auto& contact : body->second.contact_pts) {
                const Eigen::Vector4d local(contact.pos.x(), contact.pos.y(),
                                            contact.pos.z(), 1.0);
                const Eigen::Vector3d world = (world_T_body * local).head<3>();
                frame.contacts.push_back({world.x(), world.z()});
            }
        }

        if (joint.type == Model::JointType::Free ||
            joint.type == Model::JointType::Fixed) continue;

        for (int local_dof = 0; local_dof < joint.DOF; ++local_dof) {
            const int index = joint.dof_idx.at(local_dof);
            const double minimum =
                local_dof < static_cast<int>(joint.q_min.size())
                    ? joint.q_min[local_dof] : -3.14159265358979323846;
            const double maximum =
                local_dof < static_cast<int>(joint.q_max.size())
                    ? joint.q_max[local_dof] : 3.14159265358979323846;
            frame.telemetry.push_back({joint.name, state.q[index],
                                       state.qdot[index], state.tau[index],
                                       minimum, maximum});
        }
    }
    return frame;
}

template<int DOF>
Frame makeFrame(const Utils::SimState& state,
                const Model::Robot<DOF>& robot) {
    return makeFrameImpl(state, robot, nullptr);
}

template<int DOF>
Frame makeFrame(const Utils::SimState& state,
                const Model::Robot<DOF>& robot,
                const Eigen::VectorXd& fixed_base_q) {
    Frame frame = makeFrameImpl(state, robot, &fixed_base_q);
    frame.fixed_base_pose = true;
    return frame;
}

}  // namespace Detail

template<int DOF>
Commands Visualizer::render(const Utils::SimState& state,
                            const Model::Robot<DOF>& robot) {
    return render(Detail::makeFrame(state, robot));
}

}  // namespace Visualizer
