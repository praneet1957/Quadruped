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
        Body body               = robot.bodies.at(body_id);
        Eigen::Vector3d r       = body.joint_T_body.topRightCorner<3,1>();
        Eigen::Matrix3d R       = body.joint_T_body.topLeftCorner<3,3>();
        Eigen::Matrix3d cx      = Utils::skew(r);
        Eigen::Matrix3d I_frame = R * body.I * R.transpose() + body.mass*(cx*cx.transpose());

        // compute I_spatial for twist wrench formulation
        I_spatial = Eigen::Matrix<double,6,6>::Zero();
        I_spatial.topLeftCorner<3,3>()      = I_frame;
        I_spatial.topRightCorner<3,3>()     = body.mass*cx;
        I_spatial.bottomLeftCorner<3,3>()   = body.mass*cx.transpose();
        I_spatial.bottomRightCorner<3,3>()  = body.mass*Eigen::Matrix3d::Identity();
    }
}