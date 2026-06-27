#ifndef DYNAMICS
#define DYNAMICS

#include "model.h"
#include "utilities.h"

namespace Dynamics{   
    template<typename RobotType>                                                                                       
    class RigidBodyDynamics {
    
        public:
            RigidBodyDynamics();

            ~RigidBodyDynamics();

            void init(RobotType& bot){
                robot = bot;
                gravity = 9.8;
            }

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
                const Model::Site& site
            );

            // Recursive Newton-Euler (inverse dynamics)
            // Input: q, qdot, qddot → Output: joint torques
            Eigen::VectorXd inverseDynamics(
                const Eigen::VectorXd& q,
                const Eigen::VectorXd& qdot,
                const Eigen::VectorXd& qddot,
                const Eigen::MatrixXd& F_ext,
                const Model::Site& site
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

            Eigen::Vector3d computeContactSpatialForceOnBody(
                const int body_id
            )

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





#endif