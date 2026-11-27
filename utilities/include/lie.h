#ifndef LIE_ALGEBRA
#define LIE_ALGEBRA
#include "Eigen/Dense"

namespace Utils {
// 6-vector: [w; v] — angular first, then linear
// This is the screw axis ξ
using Twist = Eigen::Matrix<double, 6, 1>;

// 6x6 group adjoint representation
using Adjoint = Eigen::Matrix<double, 6, 6>;

// SE(3) — just Matrix4d,
using SE3 = Eigen::Matrix4d;

// se(3) — 4x4 skew form, also Matrix4d storage
using se3 = Eigen::Matrix4d;


inline Eigen::Matrix3d skew(const Eigen::Vector3d& w) {
    Eigen::Matrix3d S;
    S << 0, -w[2], w[1],
        w[2], 0, -w[0],
    -w[1], w[0], 0;
    return S;
}

// The exponential map: se(3) → SE(3)
// For revolute joint: xi = [ω; -ω×p], theta = joint angle
inline SE3 expMap(const Twist& xi, double theta) { // check this function once
    Eigen::Vector3d w = xi.head<3>();   // angular part (axis)
    Eigen::Vector3d v = xi.tail<3>();   // linear part

    SE3 T = SE3::Identity();

    double wn = w.norm();
    if (wn < 1e-10) {
        // Pure translation
        T.topRightCorner<3,1>() = v * theta;
        return T;
    }

    // Rodrigues for rotation
    Eigen::Matrix3d wx = skew(w / wn);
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

inline se3 hat(const Eigen::MatrixXd& xi) {
    se3 X = se3::Identity();
    for(int i = 0; i < xi.cols(); ++i) {
        Twist twist = xi.col(i);
        se3 Xi = se3::Identity();
        Xi.topLeftCorner<3,3>()  = skew(twist.head<3>());   // ω×
        Xi.topRightCorner<3,1>() = twist.tail<3>();          // v
        X = X * Xi;
    }
    return X;
}

// inverse of the hat 
inline Twist vee(const se3& Xi) {
    Twist xi;
    xi.tail<3>() = Xi.topRightCorner<3,1>();                         // v
    xi.head<3>() = Eigen::Vector3d(Xi(2,1), Xi(0,2), Xi(1,0));       // ω
    return xi;
}

// Lie-algebra adjoint (spatial motion cross-product operator).
// For twists ordered as V = [w; v], ad(V) = [[w×, 0], [v×, w×]] and ad(V) * U is the Lie bracket [V, U].
inline Adjoint ad(const Twist& V) {
    const Eigen::Vector3d v = V.tail<3>();
    const Eigen::Vector3d w = V.head<3>();

    Adjoint result = Adjoint::Zero();
    result.topLeftCorner<3,3>()     = skew(w);
    result.bottomLeftCorner<3,3>()  = skew(v);
    result.bottomRightCorner<3,3>() = skew(w);
    return result;
}


inline Adjoint Adj(const SE3& T){
    Eigen::Matrix3d R        = T.topLeftCorner<3,3>();
    Eigen::Vector3d p        = T.topRightCorner<3,1>();
    Adjoint adj       = Adjoint::Zero();
    // For [w; v]: Adj = [[R, 0], [[p]R, R]]
    adj.topLeftCorner<3,3>()     = R;                   // angular-angular
    adj.bottomLeftCorner<3,3>()  = skew(p) * R;         // linear-angular coupling
    adj.bottomRightCorner<3,3>() = R;                   // linear-linear
    return adj;
}

}
#endif
