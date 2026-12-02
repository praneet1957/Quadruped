#pragma once

#include "model.h"
#include "dynamics.h"
#include "utilities.h"
#include "visualizer.h"
#include <csignal>
#include <atomic>
#include <chrono>
#include <mutex>

template<int DOF>
Model::Robot<DOF> buildPlanarLeg() {
    // define the robot
    Model::Robot<DOF> planar_leg;
    // planar_leg.dof     = DOF;    // 6 free + 1 hip + 1 ankle
    planar_leg.root_id = -1;
    planar_leg.name    = "2D_Leg";

    // Upper Leg
    Model::Body upper_leg;
    upper_leg.id       = 0;
    upper_leg.mass     = 1.0;
    upper_leg.bb_dim   << 0.05 , 0.05, 0.5; 
    upper_leg.name     = "thigh";
    {
        double r           = upper_leg.bb_dim[0]/2 ;
        double h           = upper_leg.bb_dim[2];
        upper_leg.I        << upper_leg.mass * (h * h / 12 + r * r / 4) , 0.0 , 0.0 ,
                        0.0 , upper_leg.mass * (h * h / 12 + r * r / 4) , 0.0 ,
                        0.0 , 0.0 , upper_leg.mass * (r * r / 2);

        upper_leg.joint_T_body = Eigen::Matrix4d::Identity();
        Eigen::Vector3d p(0.0, 0.0, h/2.0);
        upper_leg.joint_T_body.topLeftCorner<3,3>()  = Utils::Ry(-M_PI/2);
        upper_leg.joint_T_body.topRightCorner<3,1>() = -Utils::Ry(-M_PI/2)*p;

        // Ry(-pi/2) maps the local -x face toward nominal world -z.
        for (const double y_sign : {-1.0, 1.0}) {
            for (const double z_sign : {-1.0, 1.0}) {
                Model::ContactPoint contact;
                contact.body_id = upper_leg.id;
                contact.pos = Eigen::Vector3d(
                    -upper_leg.bb_dim[0] / 2.0,
                    y_sign * upper_leg.bb_dim[1] / 2.0,
                    z_sign * upper_leg.bb_dim[2] / 2.0);
                upper_leg.contact_pts.insert(contact);
            }
        }
    }
    planar_leg.bodies[upper_leg.id] = upper_leg;


    // Lower Leg
    Model::Body lower_leg;
    lower_leg.id       = 1;
    lower_leg.mass     = 0.75;
    lower_leg.bb_dim   << 0.04 , 0.04, 0.5; 
    lower_leg.name     = "shin";
    {
        double r           = lower_leg.bb_dim[0]/2 ;
        double h           = lower_leg.bb_dim[2];
        lower_leg.I        << lower_leg.mass * (h * h / 12 + r * r / 4) , 0.0 , 0.0 ,
                            0.0 , lower_leg.mass * (h * h / 12 + r * r / 4) , 0.0 ,
                            0.0 , 0.0 , lower_leg.mass * (r * r / 2);
        lower_leg.joint_T_body     = Eigen::Matrix4d::Identity();
        Eigen::Vector3d p(0.0 , 0.0 , h/2);
        lower_leg.joint_T_body.topLeftCorner<3,3>() = Utils::Ry(-M_PI/2);
        lower_leg.joint_T_body.topRightCorner<3,1>() = -Utils::Ry(-M_PI/2)*p;

        // Ry(-pi/2) maps the local -x face toward nominal world -z.
        for (const double y_sign : {-1.0, 1.0}) {
            for (const double z_sign : {-1.0, 1.0}) {
                Model::ContactPoint contact;
                contact.body_id = lower_leg.id;
                contact.pos = Eigen::Vector3d(
                    -lower_leg.bb_dim[0] / 2.0,
                    y_sign * lower_leg.bb_dim[1] / 2.0,
                    z_sign * lower_leg.bb_dim[2] / 2.0);
                lower_leg.contact_pts.insert(contact);
            }
        }
    }
    planar_leg.bodies[lower_leg.id] = lower_leg;

    // Foot
    Model::Body foot;
    foot.id       = 2;
    foot.mass     = 0.25;
    foot.bb_dim   << 0.1 , 0.1, 0.025; 
    foot.name     = "foot";
    {
        double l      = foot.bb_dim[0];
        double w      = foot.bb_dim[1];
        double h      = foot.bb_dim[2];
        foot.I        << foot.mass * (w * w / 12 ) , 0.0 , 0.0 ,
                            0.0 , foot.mass * (l * l / 12) , 0.0 ,
                            0.0 , 0.0 , foot.mass * ((l * l + w * w )/ 12);
        foot.joint_T_body     = Eigen::Matrix4d::Identity();
        Eigen::Vector3d p(0.0 , 0.0 , h/2);
        foot.joint_T_body.topLeftCorner<3,3>()  = Utils::Rx(M_PI/2);
        foot.joint_T_body.topRightCorner<3,1>() = -Utils::Rx(M_PI/2)*p;

        // The foot body is rotated by Rx(pi/2), so its local -y face points
        // toward world -z at the nominal pose. Use all four corners of that
        // face as ground-contact candidates.
        for (const double x_sign : {-1.0, 1.0}) {
            for (const double z_sign : {-1.0, 1.0}) {
                Model::ContactPoint contact;
                contact.body_id = foot.id;
                contact.pos = Eigen::Vector3d(
                    x_sign * l / 2.0,
                    -w / 2.0,
                    z_sign * h / 2.0);
                foot.contact_pts.insert(contact);
            }
        }
    }
    planar_leg.bodies[foot.id] = foot;

    // free joint to world
    Model::Joint hip;
    hip.id             = 0;        
    hip.name           = "hip";
    hip.parent_body_id = planar_leg.root_id;        // robot route
    hip.child_body_id  = upper_leg.id;              // thigh body
    hip.type           = Model::JointType::Free;
    hip.T              = Eigen::Matrix4d::Identity();
    hip.T_curr         = hip.T;   // initialise to rest pose
    hip.friction       = {0.0,0.0,0.0,0.0,0.0,0.0};
    hip.DOF            = 6;
    hip.dof_idx        = {0,1,2,3,4,5};
    hip.q_min = {
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity()
    };

    hip.q_max = {
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::infinity()
    };

    // Quaternion base: q = [x y z qw qx qy qz], velocity = body twist [w; v]
    // of the thigh frame, so the motion subspace is the identity.
    hip.q          = std::vector<double>(7, 0.0);
    hip.screw_axis = Eigen::MatrixXd::Identity(6, 6);

    planar_leg.joints[hip.id]            = hip;
    planar_leg.graph[planar_leg.root_id] = {-10,-10, hip.id};

    double l_thigh = planar_leg.bodies[0].bb_dim[2];
    double l_lower = planar_leg.bodies[1].bb_dim[2];

    // knee
    Model::Joint knee;
    knee.id             = 1;        
    knee.name           = "knee";
    knee.parent_body_id = upper_leg.id;        // thigh body
    knee.child_body_id  = lower_leg.id;        // shin body
    knee.dof_idx        = std::vector<int>(1,6);        
    knee.type           = Model::JointType::Revolute;
    knee.T              = Eigen::Matrix4d::Identity();
    knee.T.topRightCorner<3,1>() << l_thigh , 0.0, 0.0 ;  // offset from hip to knee along x
    knee.screw_axis     = Eigen::Matrix<double,6,1>::Zero();
    knee.screw_axis(2)  = 1.0;      // revolute about z ([w; v])
    knee.T_curr         = knee.T;   // initialise to rest pose
    knee.q_min          = {-M_PI};
    knee.q_max          = {M_PI};
    knee.friction       = {0.0}; 
    knee.DOF            = 1;
    knee.q              = {0.0};

    planar_leg.joints[knee.id] = knee;
    planar_leg.graph[hip.child_body_id]  = {planar_leg.root_id, hip.id, knee.id};



    // ankle
    Model::Joint ankle;
    ankle.id             = 2;
    ankle.name           = "ankle";
    ankle.parent_body_id = lower_leg.id;    // shin body
    ankle.child_body_id  = foot.id;        // foot body
    ankle.dof_idx        = std::vector<int>(1,7);        
    ankle.type           = Model::JointType::Revolute;
    ankle.T              = Eigen::Matrix4d::Identity();
    ankle.T.topRightCorner<3,1>() = Eigen::Vector3d(l_lower, 0.0, 0.0);  // offset from hip to ankle along x
    ankle.screw_axis     = Eigen::Matrix<double,6,1>::Zero();
    ankle.screw_axis(2)  = 1.0;       // revolute about z ([w; v])
    ankle.T_curr         = ankle.T;   // initialise to rest pose
    ankle.q_min          =  {-M_PI/3};
    ankle.q_max          =  {M_PI/3};
    ankle.friction       = {0.0};
    ankle.DOF            = 1;
    ankle.q              = {0.0};

    planar_leg.joints[ankle.id] = ankle;
    planar_leg.graph[ankle.child_body_id] = {lower_leg.id, ankle.id, -4};
    planar_leg.graph[knee.child_body_id] = {upper_leg.id, knee.id, ankle.id};
    planar_leg.last_body_id = foot.id;

    // q layout: [hip x y z qw qx qy qz | knee | ankle]  (nq = 9, nv = 8)
    Model::finalize(planar_leg);

    return planar_leg;
}

template<typename RobotType>
void initSim(RobotType& robot);


void run();


void runController();

void runVisualizer();

template<typename RobotType>
Eigen::MatrixXd computeExternalTorques(const RobotType& robot, const Eigen::VectorXd& q, const Eigen::VectorXd& qdot);


void stop();

template<typename RobotType>
Eigen::VectorXd computeControl(
    const RobotType& robot,
    const Eigen::VectorXd& q,
    const Eigen::VectorXd& qdot,
    const Eigen::VectorXd& q_des);
