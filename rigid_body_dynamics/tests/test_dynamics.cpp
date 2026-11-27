#include <gtest/gtest.h>

#include <Eigen/Eigenvalues>
#include <cmath>

#include "dynamics.h"

namespace {
constexpr double kEpsilon = 1.0e-6;

template<int DOF>
Eigen::MatrixXd zeroExternalForces(const Model::Robot<DOF>& robot) {
    return Eigen::MatrixXd::Zero(6, robot.bodies.size() + 1);
}

Model::Site siteOnBody(int body_id,
                       const Eigen::Vector3d& offset = Eigen::Vector3d::Zero()) {
    Model::Site site;
    site.attached_body_id = body_id;
    site.T = Eigen::Matrix4d::Identity();
    site.T.topRightCorner<3, 1>() = offset;
    return site;
}

Model::Body makeBody(int id, double mass) {
    Model::Body body;
    body.id = id;
    body.mass = mass;
    body.name = "body_" + std::to_string(id);
    body.I = Eigen::Matrix3d::Identity() * 0.1;
    body.bb_dim = Eigen::Vector3d::Constant(0.1);
    body.joint_T_body = Eigen::Matrix4d::Identity();
    return body;
}

Model::Joint makeRevoluteJoint(int id, int parent_body_id,
                               int child_body_id, int dof_index,
                               const Eigen::Vector3d& parent_offset) {
    Model::Joint joint;
    joint.id = id;
    joint.parent_body_id = parent_body_id;
    joint.child_body_id = child_body_id;
    joint.DOF = 1;
    joint.dof_idx = {dof_index};
    joint.type = Model::JointType::Revolute;
    joint.name = "joint_" + std::to_string(id);
    joint.T = Eigen::Matrix4d::Identity();
    joint.T.topRightCorner<3, 1>() = parent_offset;
    joint.T_curr = joint.T;
    joint.world_T_joint = Eigen::Matrix4d::Identity();
    joint.screw_axis = Eigen::Matrix<double, 6, 1>::Zero();
    joint.screw_axis(2, 0) = 1.0;   // revolute about z ([w; v])
    joint.q = {0.0};
    joint.q_min = {-M_PI};
    joint.q_max = {M_PI};
    joint.friction = {0.0};
    return joint;
}

Model::Robot<2> makeTwoLinkArm() {
    Model::Robot<2> robot;
    robot.root_id = -1;
    robot.last_body_id = 1;
    robot.name = "two_link_arm";
    robot.bodies.emplace(0, makeBody(0, 1.0));
    robot.bodies.emplace(1, makeBody(1, 0.7));
    robot.joints.emplace(0, makeRevoluteJoint(
        0, robot.root_id, 0, 0, Eigen::Vector3d::Zero()));
    robot.joints.emplace(1, makeRevoluteJoint(
        1, 0, 1, 1, Eigen::Vector3d(1.0, 0.0, 0.0)));
    robot.graph[robot.root_id] = {-1, -1, 0};
    robot.graph[0] = {robot.root_id, 0, 1};
    robot.graph[1] = {0, 1, -1};
    Model::finalize(robot);
    return robot;
}

Model::Robot<1> makeVerticalSlider(double mass = 2.0) {
    Model::Robot<1> robot;
    robot.root_id = -1;
    robot.last_body_id = 0;
    robot.name = "vertical_slider";
    robot.bodies.emplace(0, makeBody(0, mass));

    Model::Joint joint;
    joint.id = 0;
    joint.parent_body_id = robot.root_id;
    joint.child_body_id = 0;
    joint.DOF = 1;
    joint.dof_idx = {0};
    joint.type = Model::JointType::Prismatic;
    joint.name = "vertical_joint";
    joint.T = Eigen::Matrix4d::Identity();
    joint.T_curr = joint.T;
    joint.world_T_joint = Eigen::Matrix4d::Identity();
    joint.screw_axis = Eigen::Matrix<double, 6, 1>::Zero();
    joint.screw_axis(5, 0) = 1.0;   // prismatic along z ([w; v])
    joint.q = {0.0};
    joint.q_min = {-10.0};
    joint.q_max = {10.0};
    joint.friction = {0.0};
    robot.joints.emplace(0, joint);
    robot.graph[robot.root_id] = {-1, -1, 0};
    robot.graph[0] = {robot.root_id, 0, -1};
    Model::finalize(robot);
    return robot;
}

Utils::Twist spatialFiniteDifference(const Eigen::Matrix4d& minus,
                                     const Eigen::Matrix4d& plus) {
    const Eigen::Matrix4d derivative = (plus - minus) / (2.0 * kEpsilon);
    const Eigen::Matrix4d spatial_hat = derivative *
        ((plus + minus) * 0.5).inverse();
    Utils::Twist result;
    result.tail<3>() = spatial_hat.topRightCorner<3, 1>();
    result.head<3>() << spatial_hat(2, 1), spatial_hat(0, 2),
                        spatial_hat(1, 0);
    return result;
}

TEST(ForwardKinematics, StoresCumulativeJointTransforms) {
    auto robot = makeTwoLinkArm();
    Dynamics::RigidBodyDynamics<Model::Robot<2>> dynamics;
    dynamics.init(robot);
    Eigen::Vector2d q(0.4, -0.7);
    dynamics.forward(robot, q);
    const Eigen::Matrix4d expected =
        robot.joints.at(0).T_curr * robot.joints.at(1).T_curr;
    EXPECT_TRUE(robot.joints.at(1).world_T_joint.isApprox(expected, 1.0e-12));
}

TEST(ForwardKinematics, EndSiteMatchesKnownConfigurations) {
    auto robot = makeTwoLinkArm();
    Dynamics::RigidBodyDynamics<Model::Robot<2>> dynamics;
    dynamics.init(robot);
    const Model::Site site = siteOnBody(1, {1.0, 0.0, 0.0});
    Eigen::Vector2d q = Eigen::Vector2d::Zero();
    auto pose = dynamics.forwardKinematics(robot, q, site);
    EXPECT_NEAR(pose(0, 3), 2.0, 1.0e-12);
    EXPECT_NEAR(pose(1, 3), 0.0, 1.0e-12);
    q << M_PI / 2.0, 0.0;
    pose = dynamics.forwardKinematics(robot, q, site);
    EXPECT_NEAR(pose(0, 3), 0.0, 1.0e-12);
    EXPECT_NEAR(pose(1, 3), 2.0, 1.0e-12);
    q << 0.0, M_PI;
    pose = dynamics.forwardKinematics(robot, q, site);
    EXPECT_NEAR(pose(0, 3), 0.0, 1.0e-12);
    EXPECT_NEAR(pose(1, 3), 0.0, 1.0e-12);
}

TEST(KinematicJacobian, MatchesSpatialFiniteDifference) {
    auto robot = makeTwoLinkArm();
    Dynamics::RigidBodyDynamics<Model::Robot<2>> dynamics;
    dynamics.init(robot);
    const Model::Site site = siteOnBody(1, {1.0, 0.0, 0.0});
    Eigen::Vector2d q(0.3, -0.6);
    const Eigen::MatrixXd analytical =
        dynamics.computeKinematicJacobian(robot, q, site);
    Eigen::MatrixXd numerical(6, 2);
    for (int index = 0; index < 2; ++index) {
        Eigen::Vector2d minus = q;
        Eigen::Vector2d plus = q;
        minus[index] -= kEpsilon;
        plus[index] += kEpsilon;
        numerical.col(index) = spatialFiniteDifference(
            dynamics.forwardKinematics(robot, minus, site),
            dynamics.forwardKinematics(robot, plus, site));
    }
    EXPECT_TRUE(analytical.isApprox(numerical, 1.0e-5))
        << "Analytical:\n" << analytical << "\nNumerical:\n" << numerical;
}

TEST(Dynamics, InverseForwardRoundTripForVerticalSlider) {
    auto robot = makeVerticalSlider();
    Dynamics::RigidBodyDynamics<Model::Robot<1>> dynamics;
    dynamics.init(robot);
    Eigen::VectorXd q(1), qdot(1), desired(1);
    q << 0.4;
    qdot << -0.2;
    desired << 1.3;
    const auto external = zeroExternalForces(robot);
    const Eigen::VectorXd tau =
        dynamics.inverseDynamics(q, qdot, desired, external);
    const Eigen::VectorXd recovered =
        dynamics.forwardDynamics(q, qdot, tau, external);
    EXPECT_TRUE(recovered.isApprox(desired, 1.0e-9));
}

TEST(Dynamics, UnforcedVerticalSliderFallsDownward) {
    auto robot = makeVerticalSlider();
    Dynamics::RigidBodyDynamics<Model::Robot<1>> dynamics;
    dynamics.init(robot);
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(1);
    const Eigen::VectorXd qddot = dynamics.forwardDynamics(
        zero, zero, zero, zeroExternalForces(robot));
    ASSERT_TRUE(qddot.allFinite());
    EXPECT_NEAR(qddot[0], -9.8, 1.0e-9);
}

TEST(Dynamics, InverseDynamicsProducesSymmetricPositiveMassMatrix) {
    auto robot = makeTwoLinkArm();
    Dynamics::RigidBodyDynamics<Model::Robot<2>> dynamics;
    dynamics.init(robot);
    const auto external = zeroExternalForces(robot);
    const Eigen::Vector2d q(0.4, -0.8);
    const Eigen::Vector2d zero = Eigen::Vector2d::Zero();
    const Eigen::VectorXd bias = dynamics.inverseDynamics(q, zero, zero, external);
    Eigen::Matrix2d mass_matrix;
    for (int index = 0; index < 2; ++index) {
        Eigen::Vector2d acceleration = Eigen::Vector2d::Zero();
        acceleration[index] = 1.0;
        mass_matrix.col(index) =
            dynamics.inverseDynamics(q, zero, acceleration, external) - bias;
    }
    EXPECT_TRUE(mass_matrix.isApprox(mass_matrix.transpose(), 1.0e-10))
        << mass_matrix;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(mass_matrix);
    ASSERT_EQ(solver.info(), Eigen::Success);
    EXPECT_GT(solver.eigenvalues().minCoeff(), 0.0) << mass_matrix;
}

TEST(ContactForce, IsZeroAboveGroundAndUpwardDuringPenetration) {
    auto robot = makeVerticalSlider();
    Model::ContactPoint point;
    point.body_id = 0;
    point.pos = Eigen::Vector3d::Zero();
    robot.bodies.at(0).contact_pts.insert(point);
    Dynamics::RigidBodyDynamics<Model::Robot<1>> dynamics;
    dynamics.init(robot);
    const Eigen::VectorXd qdot = Eigen::VectorXd::Zero(1);
    Eigen::VectorXd q(1);
    q << 0.1;
    EXPECT_TRUE(dynamics.computeContactSpatialForceOnBody(0, q, qdot)
                    .isApprox(Utils::Twist::Zero(), 1.0e-12));
    q << -0.1;
    const Utils::Twist wrench =
        dynamics.computeContactSpatialForceOnBody(0, q, qdot);
    EXPECT_NEAR(wrench[5], 100.0, 1.0e-9);
    EXPECT_TRUE(wrench.head<3>().isZero(1.0e-12));
}
}  // namespace
