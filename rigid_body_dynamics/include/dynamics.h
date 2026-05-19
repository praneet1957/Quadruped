#ifndef DYNAMICS
#define DYNAMICS
#include <Eigen/Dense>
#include <vector>
#include <string>
#include "model.h"

namespace Dynamics{

    class RigidBodyDynamics {

        public:
            RigidBodyDynamics();

            ~RigidBodyDynamics();

            Eigen::Matrix4d forwardKinematics(
                Robot &robot,
                const Eigen::VectorXd& qpos,
                const Site& site);

            Eigen::VectorXd InverseKinematics(
                Robot &robot,
                const Site& site,
                const Eigen::Matrix4d& final_pose);

            Eigen::MatrixXd computeKinematicJacobian(
                Robot &robot,
                const Eigen::VectorXd& qpos,
                const Site& site);

            // Input: q, qdot, tau → Output: qddot
            Eigen::VectorXd forwardDynamics(
                const Eigen::VectorXd& q, 
                const Eigen::VectorXd& qdot, 
                const Eigen::VectorXd& tau);

            // Recursive Newton-Euler (inverse dynamics)
            // Input: q, qdot, qddot → Output: joint torques
            Eigen::VectorXd inverseDynamics(
                const Eigen::VectorXd& q,
                const Eigen::VectorXd& qdot,
                const Eigen::VectorXd& qddot);
    
            // Mass matrix M(q)
            Eigen::MatrixXd massMatrix(
                const Eigen::VectorXd& q);

            // Obtain site pos
            Eigen::Matrix4d obtainSitePose(
                Model::Robot &robot,
                const Eigen::VectorXd& qpos, 
                const Site& site);

            // Forward each joint
            void forward(
                Model::Robot &robot, 
                const Eigen::VectorXd& qpos);

        private:
            Model::Robot robot;

            // Gradient of forward kinematics w.r.t q
            // Essential for MPC
            Eigen::MatrixXd dFK_dq(
                const Eigen::VectorXd& q,
                const Site& site);

                

    };
}





#endif