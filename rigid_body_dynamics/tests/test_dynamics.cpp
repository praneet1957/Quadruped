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
    EXPECT_NEAR(wrench[5], dynamics.contact.kp * 0.1, 1.0e-9);
    EXPECT_TRUE(wrench.head<3>().isZero(1.0e-12));
}

// Free fall has constant qddot = -g, so semi-implicit Euler is exact in closed form:
// qdot_n = -g n dt,  q_n = -g dt^2 n(n+1)/2
TEST(Integrator, EulerEvaluatesDynamicsEachStep) {
    auto robot = makeVerticalSlider();
    Dynamics::RigidBodyDynamics<Model::Robot<1>> dynamics;
    dynamics.init(robot);
    Utils::EulerIntegrator euler;
    const auto external = zeroExternalForces(robot);
    Eigen::VectorXd q = Eigen::VectorXd::Zero(1), qdot = q, qddot = q, tau = q;
    const double dt = 0.01;
    const int steps = 50;
    for (int k = 0; k < steps; ++k) {
        euler.step(q, qdot, qddot, tau, external,
            [&](const Eigen::VectorXd& q, const Eigen::VectorXd& qdot,
                const Eigen::VectorXd& tau, const Eigen::MatrixXd& F) {
                return dynamics.forwardDynamics(q, qdot, tau, F);
            }, dt);
    }
    EXPECT_NEAR(qddot[0], -9.8, 1.0e-9);
    EXPECT_NEAR(qdot[0], -9.8 * steps * dt, 1.0e-9);
    EXPECT_NEAR(q[0], -9.8 * dt * dt * steps * (steps + 1) / 2.0, 1.0e-9);
}

Model::Robot<1> makeVerticalSliderWithContact() {
    auto robot = makeVerticalSlider();
    Model::ContactPoint point;
    point.body_id = 0;
    point.pos = Eigen::Vector3d::Zero();
    robot.bodies.at(0).contact_pts.insert(point);
    return robot;
}

TEST(ContactForce, NormalDampingUsesContactPointVelocity) {
    auto robot = makeVerticalSliderWithContact();
    Dynamics::RigidBodyDynamics<Model::Robot<1>> dynamics;
    dynamics.init(robot);
    Eigen::VectorXd q(1), qdot(1);
    q << -0.1;
    qdot << -0.5;   // moving into the ground → extra push
    const Utils::Twist wrench =
        dynamics.computeContactSpatialForceOnBody(0, q, qdot);
    EXPECT_NEAR(wrench[5],
                dynamics.contact.kp * 0.1 + dynamics.contact.kd * 0.5, 1.0e-9);
}

TEST(ContactForce, GroundNeverPulls) {
    auto robot = makeVerticalSliderWithContact();
    Dynamics::RigidBodyDynamics<Model::Robot<1>> dynamics;
    dynamics.init(robot);
    Eigen::VectorXd q(1), qdot(1);
    q << -0.01;
    qdot << 100.0;  // leaving fast: spring-damper alone would be negative
    EXPECT_TRUE(dynamics.computeContactSpatialForceOnBody(0, q, qdot)
                    .isApprox(Utils::Twist::Zero(), 1.0e-12));
}

// Body held 0.1 m below ground, sliding along world x.
Model::Robot<1> makeHorizontalSliderInGround() {
    auto robot = makeVerticalSliderWithContact();
    auto& joint = robot.joints.at(0);
    joint.T.topRightCorner<3, 1>() << 0.0, 0.0, -0.1;
    joint.T_curr = joint.T;
    joint.screw_axis.setZero();
    joint.screw_axis(3, 0) = 1.0;   // prismatic along x ([w; v])
    return robot;
}

TEST(ContactForce, FrictionOpposesSlipAndIsCappedByCoulomb) {
    auto robot = makeHorizontalSliderInGround();
    Dynamics::RigidBodyDynamics<Model::Robot<1>> dynamics;
    dynamics.init(robot);
    const double f_n = dynamics.contact.kp * 0.1;
    Eigen::VectorXd q = Eigen::VectorXd::Zero(1), qdot(1);

    qdot << 0.5;    // slow slip → viscous regime
    Utils::Twist wrench = dynamics.computeContactSpatialForceOnBody(0, q, qdot);
    EXPECT_NEAR(wrench[5], f_n, 1.0e-9);
    EXPECT_NEAR(wrench[3], -dynamics.contact.kd_t * 0.5, 1.0e-9);

    qdot << 100.0;  // fast slip → saturates at mu * f_n
    wrench = dynamics.computeContactSpatialForceOnBody(0, q, qdot);
    EXPECT_NEAR(wrench[3], -dynamics.contact.mu * f_n, 1.0e-9);
}
// ------------------------------------------------------- quaternion base ----

// One body on a Free joint. COM offset from the joint and a non-diagonal-looking
// inertia so that rotation/translation coupling is exercised.
Model::Robot<6> makeFreeBody() {
    Model::Robot<6> robot;
    robot.root_id = -1;
    robot.last_body_id = 0;
    robot.name = "free_body";
    Model::Body body = makeBody(0, 2.0);
    body.I = Eigen::Vector3d(0.1, 0.2, 0.3).asDiagonal();
    body.joint_T_body.topRightCorner<3, 1>() << 0.1, -0.05, 0.02;
    robot.bodies.emplace(0, body);

    Model::Joint joint;
    joint.id = 0;
    joint.parent_body_id = robot.root_id;
    joint.child_body_id = 0;
    joint.DOF = 6;
    joint.dof_idx = {0, 1, 2, 3, 4, 5};
    joint.type = Model::JointType::Free;
    joint.name = "base";
    joint.T = Eigen::Matrix4d::Identity();
    joint.T_curr = joint.T;
    joint.world_T_joint = Eigen::Matrix4d::Identity();
    robot.joints.emplace(0, joint);
    robot.graph[robot.root_id] = {-1, -1, 0};
    robot.graph[0] = {robot.root_id, 0, -1};
    Model::finalize(robot);
    return robot;
}

Eigen::VectorXd freeBodyPose() {
    Eigen::VectorXd q(7);
    const Eigen::Quaterniond quat =
        Eigen::Quaterniond(Eigen::AngleAxisd(1.1, Eigen::Vector3d(0.3, -0.5, 0.8).normalized()));
    q << 0.2, -0.4, 0.7, quat.w(), quat.x(), quat.y(), quat.z();
    return q;
}

TEST(FreeJoint, FinalizeGivesSevenConfigEntries) {
    const auto robot = makeFreeBody();
    EXPECT_EQ(robot.nq, 7);
    EXPECT_EQ(robot.dof, 6);
    EXPECT_EQ(robot.joints.at(0).q_idx, 0);
    EXPECT_EQ(robot.joints.at(0).NQ, 7);
}

// Perturb along each velocity direction on the manifold: q (+) (+-eps e_i).
TEST(FreeJoint, JacobianMatchesFiniteDifferenceOnManifold) {
    auto robot = makeFreeBody();
    Dynamics::RigidBodyDynamics<Model::Robot<6>> dynamics;
    dynamics.init(robot);
    const Model::Site site = siteOnBody(0, {0.3, 0.1, -0.2});
    const Eigen::VectorXd q = freeBodyPose();
    const Eigen::MatrixXd analytical = dynamics.computeKinematicJacobian(robot, q, site);
    Eigen::MatrixXd numerical(6, 6);
    for (int i = 0; i < 6; ++i) {
        const Eigen::VectorXd e = Eigen::VectorXd::Unit(6, i);
        numerical.col(i) = spatialFiniteDifference(
            dynamics.forwardKinematics(robot, Model::integrate(robot, q, e, -kEpsilon), site),
            dynamics.forwardKinematics(robot, Model::integrate(robot, q, e, kEpsilon), site));
    }
    EXPECT_TRUE(analytical.isApprox(numerical, 1.0e-5))
        << "Analytical:\n" << analytical << "\nNumerical:\n" << numerical;
}

// A body at rest only feels gravity: no spin, linear accel = R^T g in the body frame.
TEST(FreeJoint, FallsWithGravityWithoutSpinning) {
    auto robot = makeFreeBody();
    Dynamics::RigidBodyDynamics<Model::Robot<6>> dynamics;
    dynamics.init(robot);
    const Eigen::VectorXd q = freeBodyPose();
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(6);
    const Eigen::VectorXd a = dynamics.forwardDynamics(q, zero, zero, zeroExternalForces(robot));
    const Eigen::Matrix3d R =
        Eigen::Quaterniond(q[3], q[4], q[5], q[6]).toRotationMatrix();
    EXPECT_TRUE(a.head<3>().isZero(1.0e-9)) << a.transpose();
    EXPECT_TRUE(a.tail<3>().isApprox(R.transpose() * Eigen::Vector3d(0, 0, -9.8), 1.0e-9))
        << a.transpose();
}

// Constant body twist: many small integrate() steps must equal T * exp(V t).
TEST(FreeJoint, IntegrateFollowsConstantTwistExactly) {
    const auto robot = makeFreeBody();
    Eigen::VectorXd q = freeBodyPose();
    Eigen::VectorXd V(6);
    V << 0.4, -1.3, 2.1, 0.5, 0.2, -0.7;   // [w; v]
    const Eigen::Quaterniond q0(q[3], q[4], q[5], q[6]);
    Eigen::Matrix4d T0 = Eigen::Matrix4d::Identity();
    T0.topLeftCorner<3, 3>() = q0.toRotationMatrix();
    T0.topRightCorner<3, 1>() = q.head<3>();

    const double dt = 0.01;
    for (int k = 0; k < 300; ++k) q = Model::integrate(robot, q, V, dt);

    const Eigen::Matrix4d expected = T0 * Utils::expMap(V, 300 * dt);
    const Eigen::Quaterniond quat(q[3], q[4], q[5], q[6]);
    EXPECT_NEAR(quat.norm(), 1.0, 1.0e-12);
    EXPECT_TRUE(quat.toRotationMatrix().isApprox(expected.topLeftCorner<3, 3>(), 1.0e-9));
    EXPECT_TRUE(q.head<3>().isApprox(expected.topRightCorner<3, 1>(), 1.0e-9));
}

// Tumbling through every orientation (incl. where Euler angles would lock):
// nothing blows up, and the energy error is pure integration error, i.e. it
// shrinks with dt. RK4 averaging body twists on SE(3) is 2nd order, so halving
// dt cuts the drift ~4x (a physics bug would leave a drift that does not shrink).
TEST(FreeJoint, TumblingBodyConservesEnergy) {
    auto robot = makeFreeBody();
    Dynamics::RigidBodyDynamics<Model::Robot<6>> dynamics;
    dynamics.init(robot);
    const auto external = zeroExternalForces(robot);
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(6);

    auto energy = [&](const Eigen::VectorXd& q, const Eigen::VectorXd& v) {
        Eigen::MatrixXd M(6, 6);
        const Eigen::VectorXd bias = dynamics.inverseDynamics(q, zero, zero, external);
        for (int i = 0; i < 6; ++i)
            M.col(i) = dynamics.inverseDynamics(q, zero, Eigen::VectorXd::Unit(6, i), external) - bias;
        Model::Robot<6> r = robot;
        dynamics.forward(r, q);
        const double z_com = (r.joints.at(0).world_T_joint * r.bodies.at(0).joint_T_body)(2, 3);
        return 0.5 * v.dot(M * v) + r.bodies.at(0).mass * 9.8 * z_com;
    };

    // relative energy drift after 0.5 s of tumbling with time step dt
    auto drift = [&](double dt) {
        Eigen::VectorXd q = freeBodyPose(), v(6), a = zero;
        v << 3.0, 5.0, -4.0, 0.5, -0.3, 2.0;   // fast spin about a non-principal axis
        const double E0 = energy(q, v);
        Utils::RK4Integrator rk4;
        for (int k = 0; k < int(0.5 / dt + 0.5); ++k) {
            rk4.step(q, v, a, zero, external,
                [&](const Eigen::VectorXd& q, const Eigen::VectorXd& v,
                    const Eigen::VectorXd& tau, const Eigen::MatrixXd& F) {
                    return dynamics.forwardDynamics(q, v, tau, F);
                },
                dt,
                [&](const Eigen::VectorXd& q, const Eigen::VectorXd& v, double h) {
                    return Model::integrate(robot, q, v, h);
                });
            if (!q.allFinite() || !v.allFinite()) return 1.0e9;
        }
        return std::abs(energy(q, v) - E0) / std::abs(E0);
    };

    const double coarse = drift(0.002), fine = drift(0.001);
    EXPECT_LT(coarse, 1.0e-4);
    EXPECT_LT(fine, coarse / 3.0) << "coarse " << coarse << "  fine " << fine;
}
}  // namespace
