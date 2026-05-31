#ifndef LIE_ALGEBRA
#define LIE_ALGEBRA
#include "Eigen/Dense"
using namespace Utils;


// 6-vector: [v; w] — linear first, then angular
// This is the screw axis ξ
using Twist = Eigen::Matrix<double, 6, 1>;

// 6x6 group adjoint representation
using Adjoint = Eigen::Matrix<double, 6, 6>;

// SE(3) — just Matrix4d,
using SE3 = Eigen::Matrix4d;

// se(3) — 4x4 skew form, also Matrix4d storage
using se3 = Eigen::Matrix4d;


inline Eigen::Matrix3d skew(const Eigen::vector3d& w) {
    Eigen::Matrix3d S;
    S << 0, -w(2), w(1),
     w(2), 0, -w(0),
    -w(1), w(0), 0;
}

// Inverse: 4x4 se(3) → twist vector
inline Utils::Twist vee(const Utils::se3& Xi) {
    Utils::Twist xi;
    xi.head<3>() = Xi.topRightCorner<3,1>();
    xi.tail<3>() = Eigen::Vector3d(Xi(2,1), Xi(0,2), Xi());  // from ω×
    return xi;
}

// The exponential map: se(3) → SE(3)
// For revolute joint: xi = [ω; -ω×p], theta = joint angle
inline Utils::SE3 expMap(const Utils::Twist& xi, double theta) { // check this function once
    Eigen::Vector3d w = xi.tail<3>();   // linear_part
    Eigen::Vector3d v = xi.head<3>();   // axis

    Utils::SE3 T = Utils::SE3::Identity();

    double wn = w.norm();
    if (wn < 1e-10) {
        // Pure translation
        T.topRightCorner<3,1>() = v * theta;
        return T;
    }

    // Rodrigues for rotation
    Eigen::Matrix3d wx = Utils::skew(w / wn);
    double angle = wn * theta;
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity()
                      + std::sin(angle) * wx
                      + (1 - std::cos(angle)) * wx * wx;

    // Translation part
    Eigen::Matrix3d G = Eigen::Matrix3d::Identity() * theta
                      + (1 - std::cos(angle)) / wn * wx
                      + (theta - std::sin(angle) / wn) * wx * wx;

    T.topLeftCorner<3,3>()  = R;
    T.topRightCorner<3,1>() = G * v;
    return T;
}

// [v; ω] convention — linear first
// power utility
inline Utils::se3 hat(const Utils::Twist& xi) {
    Utils::se3 Xi = Utils::se3::Identity();
    Xi.topLeftCorner<3,3>()  = Utils::skew(xi.tail<3>());   // ω× — now tail
    Xi.topRightCorner<3,1>() = xi.head<3>();                // v  — now head
    return Xi;
}

// inverse of the hat 
inline Utils::Twist vee(const Utils::se3& Xi) {
    Utils::Twist xi;
    xi.head<3>() = Xi.topRightCorner<3,1>();                         // v
    xi.tail<3>() = Eigen::Vector3d(Xi(2,1), Xi(0,2), Xi(1,0));       // ω
    return xi;
}


inline Utils::Adjoint Adj(const Utils::SE3 &T){
    Eigen::Matrix3d R        = T.topLeftCorner<3,3>();
    Eigen::Vector3d p        = T.topRightCorner<3,1>();
    Utils::Adjoint adj       = Utils::Adjoint::Identity();
    adj.topLeftCorner<3,3>()     = R;                   // linear-linear
    adj.topRightCorner<3,3>()    = Utils::skew(p) * R;  // linear-angular coupling
    adj.bottomRightCorner<3,3>() = R;                   // angular-angular
    return adj;
}


#endif