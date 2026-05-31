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
                                * Utils::SE3::expMap(joint.screw_axis, joint.q);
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

Eigen::MatrixXd RigidBodyDynamics::computeKinematicJacobian(Model::Robot &robot, const Eigen::VectorXd& qpos, const Site& site){
    // Jacobian x_dot = Jq_dot
    
    Model::Robot robo = robot;
    forward(robot, qpos);

    Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, robot.dof);

    // need them root→site order for world_T_joint computation
    std::vector<int> chain;
    Model::rootToSiteChain(robot, site, chain);

    Eigen::Matrix4d world_T_joint = Eigen::Matrix4d::Identity();

    for(int joint_id : chain){

        const auto& joint = robot.joints.at(joint_id);

        world_T_joint = world_T_joint * joint.T_current;
        Model::Twist col = Utils::Adj(world_T_joint) * joint.screw_axis;

        J.col(joint.dof_index) = col;
    }
}


void RigidBodyDynamics::forwardDynamics(const Eigen::VectorXd& q, const Eigen::VectorXd& qdot,  const Eigen::VectorXd& tau, const Eigen::VectorXd& F){

    // need them root→site order for world_T_joint computation
    std::vector<int> chain;
    Model::rootToSiteChain(robot, site, chain);

    Eigen::Matrix<double,robot.dof,robot.dof> M = Eigen::Matrix<double,robot.dof,robot.dof>::Zero();
    Eigen::Matrix<double,6,6> I_spatial = Eigen::Matrix<double,6,6>::Zero();
    Eigen::MatrixXd J = computeKinematicJacobian(robot, q ,site );

    for (auto joint_id : chain ){
        auto joint              = robot.joints[joint_id];
        int dof_idx             = joint.dof_idx;
        Eigen::MatrixXd J_body  = Eigen::Matrix<double,6,robot.dof>::Zero();
        J_body[:,:dof_idx]      = J[:,:dof_idx];
        Model::computeSpatialMatrix(robot, ,I_spatial);
        M                      += J_body.T*I_spatial*J_body;
    }

    Eigen::VectorXd q_ddot_temp = Eigen::VectorXd::Zero(qdot.size());
    Eigen::VectorXd h           = inverseDynamics(q, qdot, q_ddot_temp); 
    Eigen::VectorXd qddot       = M.inverse()*(tau - h - J_body.T*F_ext);

    return qddot;
}

Eigen::VectorXd RigidBodyDynamics::inverseDynamics(const Eigen::VectorXd& q, const Eigen::VectorXd& qdot,const Eigen::VectorXd& qddot, const Eigen::VectorXd& F_ext){
    
    Eigen::Matrix<double,6,robot.dof> V     = Eigen::Matrix<double,6,robot.dof>::Zero();
    Eigen::Vector<double,6,robot.dof> V_dot = Eigen::Matrix<double,6,robot.dof>::Zero();
    Eigen::Matrix<double,6,robot.dof+1> F   = Eigen::Matrix<double,6,robot.dof+1>::Zero();
    Eigen::Matrix<double,robot.dof> tau     = Eigen::Matrix<double,robot.dof>::Zero();
    std::vector<int> chain;
    Model::rootToSiteChain(robot, site, chain);

    int parent_joint_dof_idx = -1;

    for (auto& joint_id : chain){
        auto joint       = robot.joints[joint_id];
        auto &V_cur      = V[:,joint.dof_idx];
        auto &V_dot_cur  = V_dot[:,joint.dof_idx];
        if (joint_id == chain[0]){
            // Initialization of V_0 and V_dot_0
            Eigen::Vector<double, 6> V_prev     = Eigen::Vector<double,6>::Zero();
            Eigen::Vector<double, 6> V_dot_prev = Eigen::Vector<double,6>::Zero();
            V_dot_prev[2]                       = -gravity;
        } else {
            auto &V_prev      = V[:,parent_joint_dof_idx];
            auto &V_dot_prev  = V_dot[:,parent_joint_dof_idx];
        }

        V_cur                = joint.screw_axis*qdot[joint.dof_idx] + Utils::Adj(joint.T).transpose()*V_prev; 
        Utils::SE3 V_i       = Utils::hat(V_cur) 
        V_dot_cur            = joint.screw_axis*qddot[joint.dof_idx] + Utils::Adj(joint.T).transpose()*V_dot_prev + Utils::Adj(V_i)*joint.screw_axis*qdot[joint.dof_idx];
        parent_joint_dof_idx = joint.dof_idx;
    }

    F[:,robot.dof] = F_ext;

    for (int joint_id : chain ){
        auto joint                  = robot.joints[joint_id];
        int body_id                 = joint.child_body_id;
        Eigen::Matrix<double,6,6> I_spatial ;
        computeSpatialMatrix(robot, body_id, I_spatial);
        F[:,joint.dof_idx]           = Utils::Adj(joint.T).transpose()*F[:,joint.dof_idx] + I_spatial*V_dot[:,joint.dof_idx] - Utils::Adj(V_i)*I_spatial*V[:,joint.dof_idx];
        tau[joint.dof_idx]           = F[:,joint.dof_idx].transpose()*joint.screw_axis;
    }

    return tau;
}



