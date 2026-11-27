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
}
