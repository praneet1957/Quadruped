#include "dynamics.h"

using namespace Dynamics;

template<typename RobotType>
RigidBodyDynamics<RobotType>::RigidBodyDynamics()
    : gravity(-9.8)
{}

template<typename RobotType>
RigidBodyDynamics<RobotType>::~RigidBodyDynamics() = default;

template<typename RobotType>
void RigidBodyDynamics<RobotType>::init(RobotType& bot){
                robot   = bot;
                Model::finalize(robot);   // q layout (idempotent; builders should call it too)
                gravity = -9.8;
}

template<typename RobotType>
Eigen::Matrix4d RigidBodyDynamics<RobotType>::obtainSitePose(RobotType &robot, const Eigen::VectorXd& qpos, const Model::Site& site){
    // obtain the transform from the body to site.
    const int body_id =
        site.attached_body_id == -2
            ? robot.last_body_id
            : site.attached_body_id;

    const auto& node  = robot.graph.at(body_id);
    const auto& joint = robot.joints.at(node.parent_joint_id);
    const auto& body  = robot.bodies.at(body_id);

    return joint.world_T_joint *
        body.joint_T_body *
        site.T;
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
        world_T_curr_joint  = joint.world_T_joint;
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
    forward(robo, qpos);

    Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, robo.dof);

    // need them root→site order for world_T_joint computation
    std::vector<int> chain;
    Model::rootToSiteChain(robo, chain, site);

    // Eigen::Matrix4d world_T_joint = Eigen::Matrix4d::Identity();

    for(const int joint_id : chain){
        const auto& joint       = robo.joints.at(joint_id);
        // world_T_joint           = world_T_joint * joint.T_curr;
        Eigen::MatrixXd J_joint = Utils::Adj(joint.world_T_joint) * joint.S;
        for(int k = 0; k < joint.dof_idx.size(); k++) {
            J.col(joint.dof_idx[k]) = J_joint.col(k);
        }
    }
    // std::cout<< "Jacobian: " << std::endl << J << std::endl;

    // Include this conversion only if J.bottomRows<3>() must equal
    // the site's actual world-frame linear velocity.
    // const Eigen::Matrix4d world_T_site =
    //     obtainSitePose(robo, qpos, site);

    // J.bottomRows<3>() -=
    //     Utils::skew(world_T_site.topRightCorner<3,1>()) *
    //     J.topRows<3>()

    return J;
}

template<typename RobotType>
Eigen::VectorXd RigidBodyDynamics<RobotType>::forwardDynamics(const Eigen::VectorXd& q, const Eigen::VectorXd& qdot,  const Eigen::VectorXd& tau, const Eigen::MatrixXd& F_ext, Model::Site site){

    // need them root→site order for world_T_joint computation
    std::vector<int> chain;
    RobotType robo = robot;
    forward(robo,q);
    Model::rootToSiteChain(robo, chain, site);

    Eigen::MatrixXd M                   = Eigen::MatrixXd::Zero(robo.dof, robo.dof);
    Eigen::Matrix<double,6,6> I_spatial = Eigen::Matrix<double,6,6>::Zero();
    Eigen::MatrixXd J                   = computeKinematicJacobian(robo, q ,site );
    Eigen::VectorXd F                   = Eigen::VectorXd::Zero(robo.dof);

    for (auto joint_id : chain ){
        auto joint               = robo.joints[joint_id];
        int dof_idx              = joint.dof_idx.back();                          // last dof index of a joint
        Eigen::MatrixXd J_body   = Eigen::MatrixXd::Zero(6,robo.dof);
        J_body.leftCols(dof_idx+1) = J.leftCols(dof_idx+1);
        Model::computeSpatialMatrix(robo, joint.child_body_id,I_spatial);
        const Eigen::MatrixXd J_local = Utils::Adj(joint.world_T_joint.inverse()) * J_body;
        M                       += J_local.transpose() * I_spatial * J_local;
        F                       += J_local.transpose() * F_ext.col(joint.child_body_id);
    }                                                                              

    Eigen::VectorXd q_ddot_temp = Eigen::VectorXd::Zero(qdot.size());
    Eigen::VectorXd h           = inverseDynamics(q, qdot, q_ddot_temp, F_ext, site); 
    Eigen::VectorXd qddot       = M.inverse()*(tau - h); 

    return qddot;
}

template<typename RobotType>
Eigen::VectorXd RigidBodyDynamics<RobotType>::inverseDynamics(const Eigen::VectorXd& q, const Eigen::VectorXd& qdot,const Eigen::VectorXd& qddot, const Eigen::MatrixXd& F_ext, Model::Site site){
    RobotType robo = robot;

    Eigen::MatrixXd V     = Eigen::MatrixXd::Zero(6,robo.bodies.size());
    Eigen::MatrixXd V_dot = Eigen::MatrixXd::Zero(6,robo.bodies.size());
    Eigen::MatrixXd F     = Eigen::MatrixXd::Zero(6,robo.bodies.size()+1);
    Eigen::VectorXd tau   = Eigen::VectorXd::Zero(robo.dof);
    std::vector<int> chain;
    forward(robo,q);

    Model::rootToSiteChain(robo, chain, site);
    Eigen::Vector<double, 6> V_prev     = Eigen::Vector<double,6>::Zero();
    Eigen::Vector<double, 6> V_dot_prev = Eigen::Vector<double,6>::Zero();

    Model::Joint  prev_joint; // never to be used

    for (auto& joint_id : chain){
        auto joint          = robo.joints[joint_id];
        int child_body_id   = joint.child_body_id;
        int parent_body_id  = joint.parent_body_id;

        if (joint_id == chain[0]){
            // Initialization of V_0 and V_dot_0
            V_prev            = Eigen::Vector<double,6>::Zero();
            V_dot_prev        = Eigen::Vector<double,6>::Zero();
            V_dot_prev[5]     = -gravity;   // linear z in [w; v]
        } else {
            V_prev            = V.col(parent_body_id);
            V_dot_prev        = V_dot.col(parent_body_id);
        }
        V.col(child_body_id)  = joint.S*qdot.segment(joint.dof_idx.front(),joint.DOF) 
                                + Utils::Adj(joint.T_curr.inverse())*V_prev; 
        V_dot.col(child_body_id) = joint.S*qddot.segment(joint.dof_idx.front(),joint.DOF)
                                   + Utils::Adj(joint.T_curr.inverse())*V_dot_prev 
                                   + Utils::ad(V.col(child_body_id))*joint.S*qdot.segment(joint.dof_idx.front(),joint.DOF);
    }

    std::reverse(chain.begin(), chain.end());
    int prev_body_id = robo.bodies.size();
    for (auto& joint_id : chain){
        Eigen::Matrix<double,6,6> I_spatial ;
        auto joint                  = robo.joints[joint_id];
        int child_body_id           = joint.child_body_id;
        int parent_body_id          = joint.parent_body_id;
        // Model::computeSpatialMatrix(robo, parent_body_id, I_spatial);

        Model::computeSpatialMatrix(robo, child_body_id, I_spatial); 
        F.col(child_body_id)    +=      I_spatial*V_dot.col(child_body_id) 
                                        - Utils::ad(V.col(child_body_id)).transpose()*I_spatial*V.col(child_body_id) 
                                        - F_ext.col(child_body_id);
        tau.segment(joint.dof_idx.front(), joint.DOF)  = F.col(child_body_id).transpose()*joint.S;
        if (parent_body_id != robo.root_id)
            F.col(parent_body_id) += Utils::Adj(joint.T_curr.inverse()).transpose()*F.col(child_body_id);
    }
    // std::cout << "tau: " << tau.transpose() << std::endl;

    return tau;
}

template<typename RobotType>
Utils::Twist RigidBodyDynamics<RobotType>::computeContactSpatialForceOnBody( const int body_id, const Eigen::VectorXd& q, const Eigen::VectorXd& qdot){
    RobotType robo = robot;
    forward(robo,q);

    // compute force for each body
    auto body = robo.bodies.at(body_id);
    auto joint = robo.joints.at(robo.graph.at(body_id).parent_joint_id);
    const Eigen::Matrix4d world_T_body = joint.world_T_joint*body.joint_T_body;
    const Eigen::Matrix3d world_R_body = world_T_body.topLeftCorner<3,3>();
    Eigen::Vector3d F_total(0.0, 0.0, 0.0);
    Eigen::Vector3d tau_total(0.0, 0.0, 0.0);

    // Spatial twist of the body V_s = [w_s; v_s] (v_s is the velocity of the
    // body point at the world origin). Only computed if something touches. 
    bool have_twist = false;
    Utils::Twist V_s = Utils::Twist::Zero();

    for(const Model::ContactPoint&  pt : body.contact_pts){
        Eigen::Vector4d pt_hom(pt.pos[0],pt.pos[1],pt.pos[2],1.0);
        Eigen::Vector3d p_world = (world_T_body*pt_hom).head<3>();

        const double penetration = contact.ground_height - p_world[2];
        if (penetration <= 0.0) continue;

        if (!have_twist) {
            Model::Site body_site;
            body_site.attached_body_id = body_id;
            body_site.T = Eigen::Matrix4d::Identity();
            V_s = computeKinematicJacobian(robo, q, body_site) * qdot;
            have_twist = true;
        }

        // world velocity of the contact point: p_dot = v_s + w_s x p
        const Eigen::Vector3d p_dot =
            V_s.tail<3>() + V_s.head<3>().cross(p_world);

        // normal: spring-damper, ground can only push
        const double f_n = std::max(0.0,
            contact.kp * penetration - contact.kd * p_dot[2]);

        // tangential: viscous friction capped at the Coulomb cone
        Eigen::Vector3d v_t(p_dot[0], p_dot[1], 0.0);
        Eigen::Vector3d f_t = -contact.kd_t * v_t;
        const double f_t_max = contact.mu * f_n;
        if (f_t.norm() > f_t_max) f_t *= f_t_max / f_t.norm();

        Eigen::Vector3d F_world = f_t;
        F_world[2] = f_n;

        Eigen::Vector3d F_body = world_R_body.transpose()*F_world;
        Eigen::Vector3d tau    = (pt.pos).cross(F_body);

        F_total   += F_body;
        tau_total += tau;
    }

    Utils::Twist wrench;
    wrench.head<3>() = tau_total;   // [tau; f] pairs with [w; v]
    wrench.tail<3>() = F_total;

    Utils::Adjoint Adj_jb = Utils::Adj(body.joint_T_body.inverse());
    wrench                = Adj_jb.transpose()*wrench;

    return wrench;
}
