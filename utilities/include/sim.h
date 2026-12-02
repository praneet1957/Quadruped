#ifndef SIM
#define SIM
#include "Eigen/Dense"
#include <fstream>
#include <string>
#include <vector>

namespace Utils {

struct SimState {
    Eigen::VectorXd q;
    Eigen::VectorXd qdot;
    Eigen::VectorXd qddot;
    Eigen::VectorXd tau;
    double t          = 0.0;    
    int    step       = 0;

    // nq = size of q, nv = size of qdot / qddot / tau (defaults to nq)
    void init(int nq, int nv = -1) {
        if (nv < 0) nv = nq;
        q     = Eigen::VectorXd::Zero(nq);
        qdot  = Eigen::VectorXd::Zero(nv);
        qddot = Eigen::VectorXd::Zero(nv);
        tau   = Eigen::VectorXd::Zero(nv);
        t     = 0.0;
        step  = 0;
    }  
};

struct SimConfig {
    double dt = 0.05;
    double sim_time = 10;
    double control_dt = 1.0;
};

// Time history of the generalized coordinates, one entry per recorded step.
struct SimLog {
    std::vector<std::string>     names;   // label for each entry of q
    std::vector<double>          t;
    std::vector<Eigen::VectorXd> q;

    void record(double time, const Eigen::VectorXd& q_now) {
        t.push_back(time);
        q.push_back(q_now);
    }

    void clear() { t.clear(); q.clear(); }

    // CSV with header "t,<names...>"
    bool writeCsv(const std::string& path) const {
        std::ofstream file(path);
        if (!file) return false;
        file << "t";
        for (const std::string& name : names) file << "," << name;
        file << "\n";
        for (std::size_t k = 0; k < t.size(); ++k) {
            file << t[k];
            for (int i = 0; i < q[k].size(); ++i) file << "," << q[k][i];
            file << "\n";
        }
        return bool(file);
    }
};

} 






#endif