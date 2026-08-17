#include <gtest/gtest.h>
#include "dynamics.h"
#include "model.h"
#include "utilities.h"

class DynamicsTest : public ::testing::Test {
protected:
    std::unique_ptr<
            Dynamics::RigidBodyDynamics<Model::Robot<2>>
        > dyn ;

    void SetUp() override {


        Model::Robot<2> planarArm;
        planarArm.root_id = -1;
        planarArm.name    = "2D_Arm";

        Model::Body link1;
        link1.id       = 0;
        link1.mass     = 1.0;
        link1.bb_dim   << 0.1, 0.1, 0.5;
        link1.name     = "link1";
        link1.I        << link1.mass * (0.5 * 0.5 / 12 + 0.1 * 0.1 / 4), 0.0, 0.0,
                          0.0, link1.mass * (0.5 * 0.5 / 12 + 0.1 * 0.1 / 4), 0.0,
                          0.0, 0.0, link1.mass * (0.1 * 0.1 / 2);
        link1.joint_T_body = Eigen::Matrix4d::Identity();
        Eigen::Vector3d p1(0.0, 0.0, 0.25);
        link1.joint_T_body.topLeftCorner<3,3>()  = Utils::Ry(-M_PI/2);
        link1.joint_T_body.topRightCorner<3,1>() = -Utils::Ry(-M_PI/2)*p1;
        planarArm.bodies[link1.id] = link1; 

        Model::Body link2;
        link2.id       = 1;
        link2.mass     = 0.5;
        link2.bb_dim   << 0.08, 0.08, 0.5;
        link2.name     = "link2";
        link2.I        << link2.mass * (0.5 * 0.5 / 12 + 0.08 * 0.08 / 4), 0.0, 0.0,
                          0.0, link2.mass * (0.5 * 0.5 / 12 + 0.08 * 0.08 / 4), 0.0,
                          0.0, 0.0, link2.mass * (0.08 * 0.08 / 2);
        link2.joint_T_body = Eigen::Matrix4d::Identity();
        Eigen::Vector3d p2(0.0, 0.0, 0.25);
        link2.joint_T_body.topLeftCorner<3,3>()  = Utils::Ry(-M_PI/2);
        link2.joint_T_body.topRightCorner<3,1>() = -Utils::Ry(-M_PI/2)*p2;      
        planarArm.bodies[link2.id] = link2;

        Model::Joint joint1;
        joint1.id             = 0;
        joint1.name           = "joint1";
        joint1.parent_body_id = planarArm.root_id;
        joint1.child_body_id  = link1.id;
        joint1.dof_idx        = std::vector<int>(1, 0);
        joint1.type           = Model::JointType::Revolute;
        joint1.T              = Eigen::Matrix4d::Identity();
        joint1.T.topRightCorner<3,1>() << 0.0, 0.0, 0.0;
        joint1.screw_axis     = Eigen::Matrix<double,6,1>::Zero();
        joint1.screw_axis(5)  = 1.0;  // revolute about z
        joint1.T_curr         = joint1.T;   // initialise to rest pose
        joint1.q_min          = {-M_PI};
        joint1.q_max          = {M_PI};
        joint1.friction       = {0.0};
        joint1.DOF            = 1;
        joint1.q              = {0.0};  

        Model::Joint joint2;
        joint2.id             = 1;
        joint2.name           = "joint2";
        joint2.parent_body_id = link1.id;
        joint2.child_body_id  = link2.id;
        joint2.dof_idx        = std::vector<int>(1, 1);
        joint2.type           = Model::JointType::Revolute;
        joint2.T              = Eigen::Matrix4d::Identity();
        joint2.T.topRightCorner<3,1>() << 0.0, 0.0, 0.5;  // offset from joint1 to joint2 along z
        joint2.screw_axis     = Eigen::Matrix<double,6,1>::Zero();
        joint2.screw_axis(5)  = 1.0;  // revolute about z
        joint2.T_curr         = joint2.T;   // initialise to rest pose
        joint2.q_min          = {-M_PI};
        joint2.q_max          = {M_PI};
        joint2.friction       = {0.0};
        joint2.DOF            = 1;
        joint2.q              = {0.0};  
        planarArm.joints[joint1.id] = joint1;
        planarArm.joints[joint2.id] = joint2;
        planarArm.graph[planarArm.root_id] = {-10, -10, joint1.id};
        planarArm.graph[joint1.child_body_id] = {planarArm.root_id, joint1.id, joint2.id};


        planarArm.graph[joint2.child_body_id] = {joint1.child_body_id, joint2.id, -4};
        planarArm.last_body_id = joint2.child_body_id;      

        dyn = std::make_unique<
            Dynamics::RigidBodyDynamics<Model::Robot<2>>
        >(planarArm);
    }
};

TEST_F(DynamicsTest, FK_ZeroConfig) {
    Eigen::VectorXd q = Eigen::VectorXd::Zero(2);
    Eigen::Matrix4d T = dyn->forwardKinematics(q, 2);

    // End effector at (l1+l2, 0) = (1.0, 0.0)
    EXPECT_NEAR(T(0,3), 1.0, 1e-10);  // x
    EXPECT_NEAR(T(1,3), 0.0, 1e-10);  // y
    EXPECT_NEAR(T(2,3), 0.0, 1e-10);  // z
}

TEST_F(DynamicsTest, FK_90Degrees) {
    Eigen::VectorXd q(2);
    q << M_PI/2, 0.0;   // first joint 90 degrees
    Eigen::Matrix4d T = dyn->forwardKinematics(q, 2);

    // End effector should be at (0, l1+l2) = (0, 1.0)
    EXPECT_NEAR(T(0,3), 0.0, 1e-10);
    EXPECT_NEAR(T(1,3), 1.0, 1e-10);
}

TEST_F(DynamicsTest, FK_Folded) {
    Eigen::VectorXd q(2);           
    q << 0.0, M_PI;     // second joint fully folded back
    Eigen::Matrix4d T = dyn->forwardKinematics(q, 2);

    // End effector back at origin (0.5 - 0.5 = 0)
    EXPECT_NEAR(T(0,3), 0.0, 1e-10);
    EXPECT_NEAR(T(1,3), 0.0, 1e-10);
}

TEST_F(DynamicsTest, Jacobian_FiniteDifference) {
    Eigen::VectorXd q(2);
    q << 0.3, -0.7;     // arbitrary non-zero config

    // Analytical Jacobian
    Eigen::MatrixXd J_analytical = dyn->jacobian(q, 2);

    // Numerical Jacobian via finite differences
    double eps = 1e-6;
    int n = q.size();
    Eigen::MatrixXd J_numerical(6, n);  // 6 rows: 3 pos + 3 rot

    for(int i = 0; i < n; i++) {
        Eigen::VectorXd q_plus  = q; q_plus(i)  += eps;
        Eigen::VectorXd q_minus = q; q_minus(i) -= eps;

        Eigen::Matrix4d T_plus  = dyn->forwardKinematics(q_plus,  2);
        Eigen::Matrix4d T_minus = dyn->forwardKinematics(q_minus, 2);

        // Position part (rows 0-2)
        J_numerical.col(i).head(3) =
            (T_plus.block<3,1>(0,3) - T_minus.block<3,1>(0,3)) / (2*eps);

        // Rotation part (rows 3-5) — skew symmetric difference
        Eigen::Matrix3d dR = (T_plus.block<3,3>(0,0) -
                              T_minus.block<3,3>(0,0)) / (2*eps)
                           * T_plus.block<3,3>(0,0).transpose();
        J_numerical(3,i) = dR(2,1);
        J_numerical(4,i) = dR(0,2);
        J_numerical(5,i) = dR(1,0);
    }

    // Should match to 1e-5
    EXPECT_LT((J_analytical - J_numerical).norm(), 1e-5)
        << "Analytical:\n" << J_analytical
        << "\nNumerical:\n" << J_numerical;
}

TEST_F(DynamicsTest, MassMatrix_Properties) {
    Eigen::VectorXd q(2);
    q << 0.4, -0.8;

    Eigen::MatrixXd M = dyn->massMatrix(q);

    // 1. Must be square (nxn)
    EXPECT_EQ(M.rows(), 2);
    EXPECT_EQ(M.cols(), 2);

    // 2. Must be symmetric
    EXPECT_LT((M - M.transpose()).norm(), 1e-10)
        << "Mass matrix not symmetric";

    // 3. Must be positive definite
    //    All eigenvalues > 0
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(M);
    double min_eigenvalue = solver.eigenvalues().minCoeff();
    EXPECT_GT(min_eigenvalue, 0.0)
        << "Mass matrix not positive definite, min eigenvalue: "
        << min_eigenvalue;

    // 4. Diagonal elements must be positive
    for(int i = 0; i < M.rows(); i++) {
        EXPECT_GT(M(i,i), 0.0);
    }
}


TEST_F(DynamicsTest, InverseDynamics_ForwardDynamics_RoundTrip) {
    // Test at multiple configurations
    std::vector<Eigen::VectorXd> test_configs = {
        (Eigen::VectorXd(2) << 0.0,   0.0).finished(),
        (Eigen::VectorXd(2) << 0.5,  -0.3).finished(),
        (Eigen::VectorXd(2) << 1.2,   0.8).finished(),
        (Eigen::VectorXd(2) << -0.7,  1.1).finished()
    };

    for(const auto& q : test_configs) {
        Eigen::VectorXd qdot(2);   qdot  << 0.1, -0.2;
        Eigen::VectorXd qddot(2);  qddot << 0.5,  0.3;  // desired acceleration

        // Step 1: ID — what torques produce qddot?
        Eigen::VectorXd tau = dyn->inverseDynamics(q, qdot, qddot);

        // Step 2: FD — apply those torques, get acceleration back
        Eigen::VectorXd qddot_recovered = dyn->forwardDynamics(q, qdot, tau);

        // Should recover original qddot to high precision
        EXPECT_LT((qddot - qddot_recovered).norm(), 1e-8)
            << "Round trip failed at q = " << q.transpose()
            << "\nExpected qddot:  " << qddot.transpose()
            << "\nRecovered qddot: " << qddot_recovered.transpose();
    }
}

TEST_F(DynamicsTest, EnergyConservation) {
    Eigen::VectorXd q(2);    q    << 0.5, 0.3;
    Eigen::VectorXd qdot(2); qdot << 0.1, 0.2;
    Eigen::VectorXd tau = Eigen::VectorXd::Zero(2);

    double dt = 0.001;
    int steps = 1000;

    double E_initial = computeEnergy(q, qdot);

    // Simulate with semi-implicit Euler
    for(int i = 0; i < steps; i++) {    
        Eigen::VectorXd qddot = dyn->forwardDynamics(q, qdot, tau);
        qdot += qddot * dt;
        q    += qdot  * dt;
    }

    double E_final = computeEnergy(q, qdot);

    // Energy should not drift more than 5% over 1 second
    EXPECT_LT(std::abs(E_final - E_initial) / E_initial, 0.05)
        << "Energy drifted from " << E_initial << " to " << E_final;
}

// Helper — add this to your test fixture
double computeEnergy(const Eigen::VectorXd& q,
                     const Eigen::VectorXd& qdot) {
    // Kinetic energy: 0.5 * qdot^T * M(q) * qdot
    Eigen::MatrixXd M = dyn->massMatrix(q);
    double KE = 0.5 * qdot.transpose() * M * qdot;

    // Potential energy: sum of m*g*h for each link COM
    double PE = 0.0;
    double g = 9.81;
    // compute COM heights from FK — specific to your implementation
    // PE += m1 * g * com1_height + m2 * g * com2_height;

    return KE + PE;
}