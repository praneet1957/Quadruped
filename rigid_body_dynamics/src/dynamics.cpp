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
    









}




