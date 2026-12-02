#ifndef DYNAMICS
#define DYNAMICS

#include <algorithm>
#include "model.h"
#include "utilities.h"

namespace Dynamics{
    // Penalty ground contact (per contact point), ground plane z = ground_height, normal +z
    struct ContactParams {
        double ground_height = 0.0;
        double kp            = 1.0e4;   // normal stiffness [N/m]
        double kd            = 50.0;    // normal damping   [N s/m]
        double mu            = 0.8;     // Coulomb friction coefficient
        double kd_t          = 100.0;   // tangential viscous gain [N s/m], capped by mu * f_n
    };

    template<typename RobotType>
    class RigidBodyDynamics {

        public:
            ContactParams contact;

            RigidBodyDynamics();

            ~RigidBodyDynamics();

            void init(RobotType& bot);

            Eigen::Matrix4d forwardKinematics(
                RobotType &robot,
                const Eigen::VectorXd& qpos,
                const Model::Site& site);

            Eigen::VectorXd InverseKinematics(
                RobotType &robot,
                const Model::Site& site,
                const Eigen::Matrix4d& final_pose);

            Eigen::MatrixXd computeKinematicJacobian(
                RobotType &robot,
                const Eigen::VectorXd& qpos,
                const Model::Site& site);

            // Input: q, qdot, tau → Output: qddot
            Eigen::VectorXd forwardDynamics(
                const Eigen::VectorXd& q, 
                const Eigen::VectorXd& qdot, 
                const Eigen::VectorXd& tau,
                const Eigen::MatrixXd& F_ext,
                Model::Site site = Model::Site()
            );

            // Recursive Newton-Euler (inverse dynamics)
            // Input: q, qdot, qddot → Output: joint torques
            Eigen::VectorXd inverseDynamics(
                const Eigen::VectorXd& q,
                const Eigen::VectorXd& qdot,
                const Eigen::VectorXd& qddot,
                const Eigen::MatrixXd& F_ext,
                Model::Site site = Model::Site()
            );
    
            // Mass matrix M(q)
            Eigen::MatrixXd massMatrix(
                const Eigen::VectorXd& q);

            // Obtain site pos
            Eigen::Matrix4d obtainSitePose(
                RobotType &robot,
                const Eigen::VectorXd& qpos, 
                const Model::Site& site);

            // Forward each joint
            void forward(
                RobotType &robot, 
                const Eigen::VectorXd& qpos);

            Utils::Twist computeContactSpatialForceOnBody(
                const int body_id,
                const Eigen::VectorXd& q,
                const Eigen::VectorXd& qdot
            );

        private:
            RobotType robot; 
            double gravity;

            // Gradient of forward kinematics w.r.t q
            // Essential for MPC
            Eigen::MatrixXd dFK_dq(
                const Eigen::VectorXd& q,
                const Model::Site& site);

                

    };
}


#include "dynamics.hpp"



#endif