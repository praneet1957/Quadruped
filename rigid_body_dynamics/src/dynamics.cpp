#include "dynamics.h"

using namespace Dynamics;

Eigen::Matrix4d RigidBodyDynamics::obtainSitePose(Model::Robot &robot, const Eigen::VectorXd& qpos, const Site& site){
    // obtain the transform from the body to site.
    int id_site_body = site.body.id;
    Eigen::Matrix4d ground_T_site = site.T ;

    // obtain transform of that particular body to ground.
    auto current_node = robot.graph[id_site_body];
    while(current_node.parent_body_id != robot.root_id){
        auto joint = robot.joints[current_node.joint_id];
        ground_T_site = joint.T_curr*ground_T_site;
        current_node   = robot.graph.at(current_node.parent_body_id)
    }

    ground_T_site = robot.joints[current_node.joint_id].T_curr*ground_T_site;
    return ground_T_site;
}

Eigen::Matrix4d RigidBodyDynamics::forwardKinematics(Model::Robot &robot, const Eigen::VectorXd& qpos, const Site& site){
    // Forward kinematics 
    Model::Robot robo = robot;

    // Forward the copied robot model
    forward(robo,qpos);

    // obtain site pose
    return obtainSitePose(robo, qpos, site);
}

void RigidBodyDynamics::forward(Model::Robot &robot, const Eigen::VectorXd& qpos){    
    // Forward each joint
    for(auto& [id,joint] : robot.joints){

        switch (joint.type){

            case Model::JointType::Revolute:
            case Model::JointType::Prismatic:
                joint.T_current = joint.T 
                                * Lie::expMap(joint.screw_axis, joint.q);
                break;

            case Model::JointType::Fixed:
                joint.T_current = joint.T;   // no motion, just copy
                break;

            case Model::JointType::Free:
                joint.T_current = joint.T 
                                * Utils::SE3::expMap(qpos.segment<6>(joint.dof_index), 1.0);
                break;

        }
    }
}

void RigidBodyDynamics::computeKinematicJacobian(Model::Robot &robot, const Eigen::VectorXd& qpos, const Site& site){
    // Jacobian x_dot = Jq_dot
    
    Model::Robot robo = robot;
    forward(robot, qpos);

    Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, robot.dof);

    // need them root→site order for world_T_joint computation
    std::vector<int> chain;
    int current_id = site.body_id;

    while (current_id != robot.root_id) {
        const auto& node = robot.graph.at(current_id);
        chain.push_back(node.joint_id);
        current_id = node.parent_body_id;
    }
    std::reverse(chain.begin(), chain.end());

    Eigen::Matrix4d world_T_joint = Eigen::Matrix4d::Identity();

    for(int joint_id : chain){

        const auto& joint = robot.joints.at(joint_id);

        world_T_joint = world_T_joint * joint.T_current;
        Model::Twist col = Utils::Adj(world_T_joint) * joint.screw_axis;

        J.col(joint.dof_index) = col;
    }
}


void RigidBodyDynamics::forwardDynamics(const Eigen::VectorXd& q, const Eigen::VectorXd& qdot,  const Eigen::VectorXd& tau){
    // derive M matrix

    // derive Inertia in joint frame
    Eigen::Matrix3d I_frame = body.I + body.mass*(body.COM.transpose()*body.COM*Eigen::Matrix3d::Identity()-body.COM*body.COM.transpose())
    Eigen::Matrix3d cx = Lie::skew(body.COM);

    // compute I_spatial for twist wrench formulation
    Eigen::Matrix<double,6,6> I_spatial = Eigen::Matrix<double,6,6>::Zero();
    I_spatial.topLeftCorner<3,3>()      = I_frame;
    I_spatial.topRightCorner<3,3>()     = body.mass*cx;
    I_spatial.bottomLeftCorner<3,3>()   = body.mass*cx.transpose();


    // need them root→site order for world_T_joint computation
    std::vector<int> chain;
    Model::rootToSiteChain(robot, site, chain);
    Eigen::Vector<double,6> V_prev = Eigen::Matrix<double,6>::Zero();
    Eigen::Vector<double,6> V_curr = Eigen::Matrix<double,6>::Zero();
    Eigen::Vector<double,6> A_prev = Eigen::Matrix<double,6>::Zero();
    Eigen::Vector<double,6> A_curr = Eigen::Matrix<double,6>::Zero();

    for (auto& joint : chain){
        V_curr = joint.screw_axis*qdot[joint.dof_idx] + Utils::Adj(joint.T).transpose()*V_prev; 
        A_curr = joint.screw_axis*qddot[joint.dof_idx] + Utils::Adj(joint.T).transpose()*A_prev + I;
    }
}

Eigen::VectorXd RigidBodyDynamics::inverseDynamics(const Eigen::VectorXd& q, const Eigen::VectorXd& qdot,const Eigen::VectorXd& qddot){
    Eigen::Matrix3d I_frame = body.I + body.mass*(body.COM.transpose()*body.COM*Eigen::Matrix3d::Identity()-body.COM*body.COM.transpose())
    Eigen::Matrix3d cx = Lie::skew(body.COM);

    // compute I_spatial for twist wrench formulation
    Eigen::Matrix<double,6,6> I_spatial = Eigen::Matrix<double,6,6>::Zero();
    I_spatial.topLeftCorner<3,3>()      = I_frame;
    I_spatial.topRightCorner<3,3>()     = body.mass*cx;
    I_spatial.bottomLeftCorner<3,3>()   = body.mass*cx.transpose();


    // need them root→site order for world_T_joint computation
    std::vector<int> chain;
    Model::rootToSiteChain(robot, site, chain);
    Eigen::Matrix<double,6,robot.dof> V = Eigen::Matrix<double,6,robot.dof>::Zero();
    Eigen::Vector<double,6,robot.dof> V_dot = Eigen::Matrix<double,6,robot.dof>::Zero();
    int parent_joint_dof_idx = -1;

    for (auto& joint_id : chain){
        auto joint = robot.joints[joint_id];
        V[:,joint.dof_idx] = joint.screw_axis*qdot[joint.dof_idx] + Utils::Adj(joint.T).transpose()*V[:,parent_joint_dof_idx]; 

        Utils::SE3 V_i = Utils::hat(V[:,joint.dof_idx] ) 
        V_dot[:,joint.dof_idx] = joint.screw_axis*qddot[joint.dof_idx] + Utils::Adj(joint.T).transpose()*V_dot[:,parent_joint_dof_idx] + Utils::Adj(V_i)*joint.screw_axis*qdot[joint.dof_idx];
    }

    Eigen::Matrix<double,6,robot.dof+1> F = Eigen::Matrix<double,6,robot.dof+1>::Zero();
    Eigen::Matrix<double,robot.dof> tau = Eigen::Matrix<double,robot.dof>::Zero();
    F[:,robot.dof] = F_eef;

    for (int i = chain.size(); i >= 0 ; i-- ){
        auto joint = robot.joints[joint_id];
        F[:,joint.dof_idx] = Utils::Adj(joint.T).transpose()*F[:,i] + I_spatial*V_dot[:,joint.dof_idx] - Utils::Adj(V_i)*I_spatial*V[:,joint.dof_idx];
        tau[i] = F[:,joint.dof_idx].transpose()*joint.screw_axis;
    }


}



