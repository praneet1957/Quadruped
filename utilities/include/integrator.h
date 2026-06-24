#ifndef INTEGRATOR
#define INTEGRATOR


#include "Eigen/Dense"
#include <functional>

namespace Utils{

template<typename fn>
class IntegratorBase {
public:
    virtual void step(Eigen::VectorXd& q,
                      Eigen::VectorXd& q_dot,
                      Eigen::VectorXd& q_ddot,
                      const Eigen::VectorXd& tau,
                      const Eigen::VectorXd& F_ext,
                      const fn& f,
                      double dt) = 0;
    virtual ~IntegratorBase() = default;
};


template<typename fn>
class EulerIntegrator : public IntegratorBase<fn> {
public:
    void step(Eigen::VectorXd& q,
              Eigen::VectorXd& q_dot,
              Eigen::VectorXd& q_ddot,
              const Eigen::VectorXd& tau,
              const Eigen::VectorXd& F_ext,
              const fn& f,
              double dt) override
    {   
        q_dot  += dt * q_ddot;   
        q     += dt * q_dot;
    }
};

template<typename fn>
class RK4Integrator : public IntegratorBase<fn> {
public:
    void step(Eigen::VectorXd& q,
              Eigen::VectorXd& q_dot,
              Eigen::VectorXd& q_ddot,
              const Eigen::VectorXd& tau,
              const Eigen::VectorXd& F_ext,
              const fn& f,
              double dt) override {
        // k1
        auto k1_ddot = f(q, q_dot, tau, F_ext);
        auto k1_dot  =  q_dot;

        // k2
        auto k2_ddot = f(
             q     + 0.5*dt*k1_dot,
             q_dot + 0.5*dt*k1_ddot,
             F_ext,
             tau);
        auto k2_dot =  q_dot + 0.5*dt*k1_ddot;

        // k3
        auto k3_ddot = f(
             q     + 0.5*dt*k2_dot,
             q_dot + 0.5*dt*k2_ddot,
             F_ext,
             tau);
        auto k3_dot =  q_dot + 0.5*dt*k2_ddot;

        // k4
        auto k4_ddot = f(
             q     + dt*k3_dot,
             q_dot + dt*k3_ddot,
             F_ext,
             tau);
        auto k4_dot =  q_dot + dt*k3_ddot;

        // weighted sum
         q_ddot  = (k1_ddot + 2*k2_ddot + 2*k3_ddot + k4_ddot) / 6.0;
         q_dot   += dt *  q_ddot;
         q       += dt * (k1_dot + 2*k2_dot + 2*k3_dot + k4_dot) / 6.0;
        }
};


}



#endif