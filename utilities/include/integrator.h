#ifndef INTEGRATOR
#define INTEGRATOR


#include "Eigen/Dense"
#include <functional>

// qddot = f(q, qdot, tau, F_ext)
using stepFn = std::function<Eigen::VectorXd(
    const Eigen::VectorXd&,   // q
    const Eigen::VectorXd&,   // q_dot
    const Eigen::VectorXd&,   // tau
    const Eigen::MatrixXd&    // F_ext
)>;

// q_next = q (+) v*dt.  q and v may differ in size (e.g. a quaternion base:
// 7 config entries, 6 velocities); pass Model::integrate for such robots.
using integrateFn = std::function<Eigen::VectorXd(
    const Eigen::VectorXd&,   // q
    const Eigen::VectorXd&,   // v
    double                    // dt
)>;

namespace Utils{

// Default when q and v have the same layout.
inline Eigen::VectorXd integrateEuclidean(const Eigen::VectorXd& q,
                                          const Eigen::VectorXd& v, double dt) {
    return q + dt * v;
}

class IntegratorBase {
public:
    virtual void step(Eigen::VectorXd& q,
                      Eigen::VectorXd& q_dot,
                      Eigen::VectorXd& q_ddot,
                      const Eigen::VectorXd& tau,
                      const Eigen::MatrixXd& F_ext,
                      const stepFn& f,
                      double dt,
                      const integrateFn& integrate = integrateEuclidean) = 0;
    virtual ~IntegratorBase() = default;
};


class EulerIntegrator : public IntegratorBase {
public:
    void step(Eigen::VectorXd& q,
              Eigen::VectorXd& q_dot,
              Eigen::VectorXd& q_ddot,
              const Eigen::VectorXd& tau,
              const Eigen::MatrixXd& F_ext,
              const stepFn& f,
              double dt,
              const integrateFn& integrate = integrateEuclidean) override
    {
        // Semi-implicit (symplectic) Euler: velocity first, then position
        // with the updated velocity. Keeps energy bounded for mechanical
        // systems, unlike explicit Euler which slowly gains energy.
        q_ddot = f(q, q_dot, tau, F_ext);
        q_dot += dt * q_ddot;
        q      = integrate(q, q_dot, dt);
    }
};

class RK4Integrator : public IntegratorBase {
public:
    void step(Eigen::VectorXd& q,
              Eigen::VectorXd& q_dot,
              Eigen::VectorXd& q_ddot,
              const Eigen::VectorXd& tau,
              const Eigen::MatrixXd& F_ext,
              const stepFn& f,
              double dt,
              const integrateFn& integrate = integrateEuclidean) override {
        // Stage velocities v_i and accelerations a_i. Every intermediate is a
        // concrete VectorXd: `auto` would keep Eigen expressions that still
        // reference q_dot, which is overwritten below.
        const Eigen::VectorXd v1 = q_dot;
        const Eigen::VectorXd a1 = f(q, v1, tau, F_ext);

        const Eigen::VectorXd v2 = v1 + 0.5 * dt * a1;
        const Eigen::VectorXd a2 = f(integrate(q, v1, 0.5 * dt), v2, tau, F_ext);

        const Eigen::VectorXd v3 = v1 + 0.5 * dt * a2;
        const Eigen::VectorXd a3 = f(integrate(q, v2, 0.5 * dt), v3, tau, F_ext);

        const Eigen::VectorXd v4 = v1 + dt * a3;
        const Eigen::VectorXd a4 = f(integrate(q, v3, dt), v4, tau, F_ext);

        // weighted sum
        q_ddot = (a1 + 2 * a2 + 2 * a3 + a4) / 6.0;
        q      = integrate(q, (v1 + 2 * v2 + 2 * v3 + v4) / 6.0, dt);
        q_dot  = v1 + dt * q_ddot;
    }
};


}



#endif
