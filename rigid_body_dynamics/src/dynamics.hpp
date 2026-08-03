#include "dynamics.h"

using namespace Dynamics;

double GROUND_REFERENCE = 0.0;
double CONTACT_KP = 1000.0;

template<typename RobotType>
RigidBodyDynamics<RobotType>::RigidBodyDynamics()
    : gravity(9.8)
{}

template<typename RobotType>
RigidBodyDynamics<RobotType>::~RigidBodyDynamics() = default;

template<typename RobotType>
void RigidBodyDynamics<RobotType>::init(RobotType& bot){
                robot   = bot;
                gravity = 9.8;
}

template<typename RobotType>
Eigen::Matrix4d RigidBodyDynamics<RobotType>::obtainSitePose(RobotType &robot, const Eigen::VectorXd& qpos, const Model::Site& site){
    // obtain the transform from the body to site.
    int id_site_body = site.attached_body_id;
    Eigen::Matrix4d ground_T_site = site.T ;

    // obtain transform of that particular body to ground.
    auto current_node = robot.graph[id_site_body];
    while(current_node.parent_body_id != robot.root_id){
        auto joint     = robot.joints[current_node.parent_joint_id];
        ground_T_site  = joint.T_curr*ground_T_site;
        current_node   = robot.graph.at(current_node.parent_body_id);
    }

    ground_T_site = robot.joints[current_node.parent_joint_id].T_curr*ground_T_site;
    return ground_T_site;
}

template<typename RobotType>
Eigen::Matrix4d RigidBodyDynamics<RobotType>::forwardKinematics(RobotType &robot, const Eigen::VectorXd& qpos, const Model::Site& site){
    // Forward kinematics 
    RobotType robo = robot;

    // Forward the copied robot model
    forward(robo,qpos);

    // obtain site pose
    return obtainSitePose(robo, qpos, site);
}

template<typename RobotType>
void RigidBodyDynamics<RobotType>::forward(RobotType &robot, const Eigen::VectorXd& qpos){    
    // Forward each joint

    auto node = robot.graph.at(robot.root_id);
    Eigen::Matrix4d world_T_curr_joint = Eigen::Matrix4d::Identity();

    while(true){
        auto& joint         = robot.joints.at(node.child_joint_id);
        joint.update(qpos);
        joint.world_T_joint = world_T_curr_joint*joint.T_curr;
        if (robot.graph.find(joint.child_body_id) != robot.graph.end()){
            node            = robot.graph.at(joint.child_body_id);
            if (robot.joints.find(node.child_joint_id) == robot.joints.end())
                break;
            else;
        } else 
            break;        
    }
}

template<typename RobotType>
Eigen::MatrixXd RigidBodyDynamics<RobotType>::computeKinematicJacobian(RobotType &robot, const Eigen::VectorXd& qpos, const Model::Site& site){
    // Jacobian x_dot = J x q_dot
    
    RobotType robo = robot;
    forward( robo, qpos);

    Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, robot.dof);

    // need them root→site order for world_T_joint computation
    std::vector<int> chain;
    Model::rootToSiteChain(robot, chain, site);

    Eigen::Matrix4d world_T_joint = Eigen::Matrix4d::Identity();

    for(int joint_id : chain){
        const auto& joint       = robot.joints.at(joint_id);
        world_T_joint           = world_T_joint * joint.T_curr;
        Eigen::MatrixXd J_joint = Utils::Adj(world_T_joint) * joint.screw_axis;
        for(int k = 0; k < joint.dof_idx.size(); k++) {
            J.col(joint.dof_idx[k]) = J_joint.col(k);
        }
    }

    return J;
}

template<typename RobotType>
Eigen::VectorXd RigidBodyDynamics<RobotType>::forwardDynamics(const Eigen::VectorXd& q, const Eigen::VectorXd& qdot,  const Eigen::VectorXd& tau, const Eigen::MatrixXd& F_ext, Model::Site site){

    // need them root→site order for world_T_joint computation
    std::vector<int> chain;
    Model::rootToSiteChain(robot, chain, site);

    Eigen::MatrixXd M                   = Eigen::MatrixXd::Zero(robot.dof, robot.dof);
    Eigen::Matrix<double,6,6> I_spatial = Eigen::Matrix<double,6,6>::Zero();
    Eigen::MatrixXd J                   = computeKinematicJacobian(robot, q ,site );
    Eigen::VectorXd F                   = Eigen::VectorXd::Zero(robot.dof);

    for (auto joint_id : chain ){
        auto joint               = robot.joints[joint_id];
        int dof_idx              = joint.dof_idx.back();                          // last dof index of a joint
        Eigen::MatrixXd J_body   = Eigen::MatrixXd::Zero(6,robot.dof);
        J_body.leftCols(dof_idx+1) = J.leftCols(dof_idx+1);
        Model::computeSpatialMatrix(robot, joint.child_body_id,I_spatial);
        M                       += J_body.transpose()*I_spatial*J_body;
        F                       += J_body.transpose()*F_ext.col(joint.child_body_id);
    }                                                                              

    Eigen::VectorXd q_ddot_temp = Eigen::VectorXd::Zero(qdot.size());
    Eigen::VectorXd h           = inverseDynamics(q, qdot, q_ddot_temp, F_ext, site); 
    Eigen::VectorXd qddot       = M.inverse()*(tau - h - F); 

    return qddot;
}

template<typename RobotType>
Eigen::VectorXd RigidBodyDynamics<RobotType>::inverseDynamics(const Eigen::VectorXd& q, const Eigen::VectorXd& qdot,const Eigen::VectorXd& qddot, const Eigen::MatrixXd& F_ext, Model::Site site){
    
    Eigen::MatrixXd V     = Eigen::MatrixXd::Zero(6,robot.bodies.size());
    Eigen::MatrixXd V_dot = Eigen::MatrixXd::Zero(6,robot.bodies.size());
    Eigen::MatrixXd F     = Eigen::MatrixXd::Zero(6,robot.bodies.size()+1);
    Eigen::VectorXd tau   = Eigen::VectorXd::Zero(robot.dof);
    std::vector<int> chain;

    Model::rootToSiteChain(robot, chain, site);
    Eigen::Vector<double, 6> V_prev     = Eigen::Vector<double,6>::Zero();
    Eigen::Vector<double, 6> V_dot_prev = Eigen::Vector<double,6>::Zero();

    Model::Joint  prev_joint; // never to be used

    for (auto& joint_id : chain){
        auto joint          = robot.joints[joint_id];
        int child_body_id   = joint.child_body_id;
        int parent_body_id  = joint.parent_body_id;

        if (joint_id == chain[0]){
            // Initialization of V_0 and V_dot_0
            V_prev            = Eigen::Vector<double,6>::Zero();
            V_dot_prev        = Eigen::Vector<double,6>::Zero();
            V_dot_prev[2]     = -gravity;
        } else {
            V_prev            = V.col(parent_body_id);
            V_dot_prev        = V_dot.col(parent_body_id);
        }
        V.col(child_body_id)  = joint.screw_axis*qdot.segment(joint.dof_idx.front(),joint.DOF) 
                                + Utils::Adj(joint.T_curr).transpose()*V_prev; 
        Utils::se3 V_i        = Utils::hat(V.col(child_body_id) );
        V_dot.col(child_body_id) = joint.screw_axis*qddot.segment(joint.dof_idx.front(),joint.DOF)
                                   + Utils::Adj(joint.T_curr).transpose()*V_dot_prev 
                                   + Utils::Adj(V_i)*joint.screw_axis*qdot.segment(joint.dof_idx.front(),joint.DOF);
    }

    std::reverse(chain.begin(), chain.end());
    int prev_body_id = robot.bodies.size();
    Eigen::Vector<double, 6> F_parent = Eigen::Vector<double,6>::Zero();
    for (auto& joint_id : chain){
        Eigen::Matrix<double,6,6> I_spatial ;
        auto joint                  = robot.joints[joint_id];
        int child_body_id           = joint.child_body_id;
        int parent_body_id          = joint.parent_body_id;
        Model::computeSpatialMatrix(robot, child_body_id, I_spatial);
        Utils::se3 V_i              = Utils::hat(V.col(child_body_id));
        if (parent_body_id == robot.root_id){
            F_parent = Eigen::Vector<double,6>::Zero(); // revisit later
        } else {
            F_parent = F.col(parent_body_id);
        }
        F.col(child_body_id)        = Utils::Adj(joint.T).transpose()*F_parent
                                    + I_spatial*V_dot.col(child_body_id) 
                                    - Utils::Adj(V_i)*I_spatial*V.col(child_body_id) 
                                    + F_ext.col(child_body_id);
        tau.segment(joint.dof_idx.front(), joint.DOF)  = F.col(child_body_id).transpose()*joint.screw_axis;
    }

    return tau;
}

template<typename RobotType>
Utils::Twist RigidBodyDynamics<RobotType>::computeContactSpatialForceOnBody( const int body_id){

    // compute force for each body
    auto body = robot.bodies.at(body_id);
    auto joint = robot.joints.at(robot.graph.at(body_id).parent_joint_id);
    Eigen::Matrix4d world_T_body = joint.world_T_joint*body.joint_T_body;
    Eigen::Vector4d F_world(0.0, 0.0, 0.0, 1.0);
    Eigen::Vector3d F_total(0.0, 0.0, 0.0);
    Eigen::Vector3d tau_total(0.0, 0.0, 0.0);

    for(const Model::ContactPoint&  pt : body.contact_pts){
        Eigen::Vector4d pt_hom(pt.pos[0],pt.pos[1],pt.pos[2],1.0);
        Eigen::Vector4d pt_world= world_T_body*pt_hom;
        if (pt_world[2] < GROUND_REFERENCE ){
            F_world[2] = CONTACT_KP * (pt_world[2]-GROUND_REFERENCE) ;
        } else {
            continue;
        }
        
        Eigen::Vector4d F_body = world_T_body.inverse()*F_world;
        Eigen::Vector3d F_body_3d(F_body[0],F_body[1],F_body[2]);
        Eigen::Vector3d tau    = (pt.pos).cross(F_body_3d);

        F_total   += F_body_3d;
        tau_total += tau;
    }

    Utils::Twist wrench;
    wrench.head<3>() = F_total;
    wrench.tail<3>() = tau_total;

    Utils::Adjoint Adj_jb = Utils::Adj(body.joint_T_body);
    wrench                = Adj_jb.transpose()*wrench;

    return wrench;
}