#include "model.h"

namespace Model{
    template<typename RobotType>
    void rootToSiteChain(const RobotType &robot,  std::vector<int>& id_chain ,const Site& site){
        id_chain.clear();
        int current_id ;
        if (site.attached_body_id != -2){
         current_id = site.attached_body_id;
        } else {
         current_id = robot.last_body_id;
        }
        while (current_id != robot.root_id) {
            const auto& node = robot.graph.at(current_id);
            id_chain.push_back(node.parent_joint_id);
            current_id = node.parent_body_id;
        }
        std::reverse(id_chain.begin(), id_chain.end());
    }

    template<typename RobotType>
    void computeSpatialMatrix(const RobotType &robot, const int body_id, Eigen::Matrix<double,6,6>& I_spatial){
        const Body& body = robot.bodies.at(body_id);

        // joint_T_body maps the body COM frame into the joint frame.
        const Eigen::Vector3d c =
            body.joint_T_body.topRightCorner<3,1>();
        const Eigen::Matrix3d R =
            body.joint_T_body.topLeftCorner<3,3>();
        const Eigen::Matrix3d c_cross = Utils::skew(c);
        const Eigen::Matrix3d I_com = R * body.I * R.transpose();
        const Eigen::Matrix3d I_joint =
            I_com + body.mass * c_cross * c_cross.transpose();

        // Spatial vectors use [omega; v]. The linear velocity is measured
        // at the joint origin and c is the joint-to-COM displacement.
        // I_spatial = [[I_joint, m[c]], [m[c]^T, m*1]]
        I_spatial = Eigen::Matrix<double,6,6>::Zero();
        I_spatial.topLeftCorner<3,3>()     = I_joint;
        I_spatial.topRightCorner<3,3>()    = body.mass * c_cross;
        I_spatial.bottomLeftCorner<3,3>()  = -body.mass * c_cross;
        I_spatial.bottomRightCorner<3,3>() =
            body.mass * Eigen::Matrix3d::Identity();
    }

    // Joints are laid out in q in the same order as in v (sorted by dof_idx).
    // A Free joint takes 7 entries [x y z qw qx qy qz] for its 6 velocities;
    // every other joint takes DOF entries.
    template<typename RobotType>
    void finalize(RobotType& robot){
        std::vector<Joint*> joints;
        for (auto& [id, joint] : robot.joints) joints.push_back(&joint);
        std::sort(joints.begin(), joints.end(), [](const Joint* a, const Joint* b) {
            return a->dof_idx.front() < b->dof_idx.front();
        });

        int next = 0;
        for (Joint* joint : joints) {
            if (joint->type == JointType::Free) {
                assert(joint->DOF == 6 && "a Free joint has 6 velocities");
                joint->NQ         = 7;
                joint->screw_axis = Eigen::MatrixXd::Identity(6, 6);   // body twist [w; v]
            } else {
                joint->NQ = joint->DOF;
            }
            joint->q_idx = next;
            next        += joint->NQ;
            joint->q.assign(joint->NQ, 0.0);
        }
        robot.nq = next;
    }

    template<typename RobotType>
    Eigen::VectorXd integrate(const RobotType& robot, const Eigen::VectorXd& q,
                              const Eigen::VectorXd& v, double dt){
        Eigen::VectorXd q_next = q;
        for (const auto& [id, joint] : robot.joints) {
            const int qi = joint.q_idx;
            if (joint.type == JointType::Free) {
                // T_next = T * exp(V dt), V = body twist [w; v] (exact for constant V)
                Eigen::Quaterniond quat(q[qi+3], q[qi+4], q[qi+5], q[qi+6]);
                quat.normalize();
                const Utils::Twist    V    = v.segment<6>(joint.dof_idx.front());
                const Eigen::Matrix4d step = Utils::expMap(V, dt);

                const Eigen::Vector3d p_next =
                    q.segment<3>(qi) + quat.toRotationMatrix() * step.topRightCorner<3,1>();
                // small rotation -> quaternion with w > 0, so q stays continuous
                const Eigen::Quaterniond dq(Eigen::Matrix3d(step.topLeftCorner<3,3>()));
                const Eigen::Quaterniond quat_next = (quat * dq).normalized();

                q_next.segment<3>(qi) = p_next;
                q_next[qi+3] = quat_next.w();
                q_next[qi+4] = quat_next.x();
                q_next[qi+5] = quat_next.y();
                q_next[qi+6] = quat_next.z();
            } else {
                for (int i = 0; i < joint.DOF; ++i)
                    q_next[qi + i] += dt * v[joint.dof_idx[i]];
            }
        }
        return q_next;
    }
}
