#ifndef DYNAMICS
#define DYNAMICS

#include "model.h"
#include "utilities"

namespace Dynamics{                                                                                          class RigidBodyDynamics {

        public:
            RigidBodyDynamics();

            ~RigidBodyDynamics();

            init(Model::Robot& robot){
                robot = robot;
                gravity = 9.8;
            }

            Eigen::Matrix4d forwardKinematics(
                Model::Robot &robot,
                const Eigen::VectorXd& qpos,
                const Site& site);

            Eigen::VectorXd InverseKinematics(
                Model::Robot &robot,
                const Site& site,
                const Eigen::Matrix4d& final_pose);

            Eigen::MatrixXd computeKinematicJacobian(
                Model::Robot &robot,
                const Eigen::VectorXd& qpos,
                const Site& site);

            // Input: q, qdot, tau → Output: qddot
            Eigen::VectorXd forwardDynamics(
                const Eigen::VectorXd& q, 
                const Eigen::VectorXd& qdot, 
                const Eigen::VectorXd& tau,
                const Eigen::MatrixXd& F_ext
            );

            // Recursive Newton-Euler (inverse dynamics)
            // Input: q, qdot, qddot → Output: joint torques
            Eigen::VectorXd inverseDynamics(
                const Eigen::VectorXd& q,
                const Eigen::VectorXd& qdot,
                const Eigen::VectorXd& qddot,
                const Eigen::MatrixXd& F_ext
            );
    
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

            Eigen::Vector3d computeContactSpatialForceOnBody(
                const int body_id
            )

        private:
            Model::Robot robot; 
            double gravity;

            // Gradient of forward kinematics w.r.t q
            // Essential for MPC
            Eigen::MatrixXd dFK_dq(
                const Eigen::VectorXd& q,
                const Site& site);

                

    };
}





#endif