#ifndef SIM
#define SIM
#include "Eigen/Dense"

namespace Utils {

struct SimState {
    Eigen::VectorXd q;
    Eigen::VectorXd qdot;
    Eigen::VectorXd qddot;
    Eigen::VectorXd tau;
    double t          = 0.0;    
    int    step       = 0;

    void init(int dof) {
        q     = Eigen::VectorXd::Zero(dof);
        qdot  = Eigen::VectorXd::Zero(dof);
        qddot = Eigen::VectorXd::Zero(dof);
        tau   = Eigen::VectorXd::Zero(dof);
        t     = 0.0;
        step  = 0;
    }  
};

struct SimConfig {
    double dt = 0.05;
    double sim_time = 10;
    double control_dt = 1.0;
};

} 






#endif