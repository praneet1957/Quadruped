#include "model.h"

namespace Model{

    void rootToSiteChain(const Model::Robot &robot, const Site& site, std::vector<int> id_chain){
        id_chain.clear();
        int current_id = site.attached_body_id;
        while (current_id != robot.root_id) {
            const auto& node = robot.graph.at(current_id);
            chain.push_back(node.joint_id);
            current_id = node.parent_body_id;
        }
        std::reverse(chain.begin(), chain.end());
    }

    void computeSpatialMatrix(const Model::Robot &robot, const int body_id, Eigen::Matrix<double,6,6>& I_spatial){
        Body body = robot.bodies[body_id];
        Eigen::Matrix3d I_frame = body.I + body.mass*(body.COM.transpose()*body.COM*Eigen::Matrix3d::Identity()-body.COM*body.COM.transpose())
        Eigen::Matrix3d cx = Lie::skew(body.COM);

        // compute I_spatial for twist wrench formulation
        I_spatial = Eigen::Matrix<double,6,6>::Zero();
        I_spatial.topLeftCorner<3,3>()      = I_frame;
        I_spatial.topRightCorner<3,3>()     = body.mass*cx;
        I_spatial.bottomLeftCorner<3,3>()   = body.mass*cx.transpose();
    }
}