#include "planar_leg.h"

std::atomic<bool> flg_run = false;
Utils::SimState sim_state;
Utils::SimConfig sim_config;
std::thread th_env;
std::thread th_controller;
Eigen::VectorXd control_input;
Utils::RK4Integrator integrator;
std::mutex m_control;


// Init poses of the Arm
Eigen::VectorXd q_init(0.0,0.0,1.1,0.0,-M_PI/2,0.0,0.0,0.0);


void signal_handler(int signal){
    flg_run = false;
}


void run() {
    int t_sleep_ms = static_cast<int>(sim_config.dt * 1000);

    try {
        while (flg_run) {
            std::this_thread::sleep_for(
                std::chrono::milliseconds(t_sleep_ms)
            );

            // F_Ext should come for environment
            Eigen::MatrixXd F_ext = computeExternalTorques(robot);

            // tau from the controller
            {
                std::lock_guard<std::mutex> lock(m_control);
                Eigen::VectorXd tau = control_input;
            }

            integrator.step(sim_state.q, 
                sim_state.qdot, 
                sim_state.qddot, 
                tau,
                [&](const Eigen::VectorXd& q,
                    const Eigen::VectorXd& qdot,
                    const Eigen::VectorXd& tau,
                    const Eigen::VectorXd& F_ext){
                        return robot.forwardDynamics(q, qdot, tau, F_ext);
                },
                sim_config.dt);

        }
    }
    catch (const std::exception& e) {
        std::cout << "Caught Exception: " << e.what() << std::endl;
    }
    catch (...) {
        std::cout << "Unknown Exception" << std::endl;
    }
}


void runController(){
    int t_sleep_ms = sim_config.control_dt*1000;

    try {
        while (flg_run) {
            std::this_thread::sleep_for(
                std::chrono::milliseconds(t_sleep_ms)
            );

            Eigen::VectorXd tau = computeControl(q_local, qdot_local, q_des);
            {
                std::lock_guard<std::mutex> lock(m_control);
                Eigen::VectorXd control_input = tau;
            }
        }
    }
    catch (const std::exception& e) {
        std::cout << "Caught Exception: " << e.what() << std::endl;
    }
    catch (...) {
        std::cout << "Unknown Exception" << std::endl;
    }


}

Eigen::MatrixXd computeExternalTorques(const Model::Robot& robot){
    Eigen::MatrixXd F_ext = Eigen::Matrix::Zero(6,robot.bodies.size()+1);
    for (const auto& body_pair : robot.bodies ){
        F_ext.col(body_pair.first) = computeContactForceOnBody(robot, body_pair.first);
    }
    return F_ext;
}

Eigen::VectorXd computeControl(const Eigen::VectorXd& q, const Eigen::VectorXd& qdot, const Eigen::VectorXd& q_des){
    Eigen::VectorXd tau_pd = Eigen::VectorXd::Zero(robot.dof);
    Eigen::VectorXd zeros  = Eigen::VectorXd::Zero(robot.dof);
    Eigen::MatrixXd F_ext = Eigen::Matrix::Zero(6,robot.bodies.size()+1);

    Eigen::VectorXd tau_grav  = inverseDynamics(q, zeros, zeros, F_ext); 

    for (const auto& [id, joint] : robot.joints) {
        // free joint is unactuated — skip
        if (joint.type == Model::JointType::Free)  continue;
        if (joint.type == Model::JointType::Fixed) continue;

        const double Kp = 80.0;
        const double Kd =  8.0;

        for (int i = 0; i < joint.dof; i++) {
            int idx = joint.dof_idx[i];

            double e   = q_des[idx]  - q[idx];
            double de  = 0.0         - qdot[idx];
            double cmd = Kp*e + Kd*de;

            // clamp to torque limit
            cmd = std::clamp(cmd, -joint.tau_max[i], joint.tau_max[i]);
            tau_pd[idx] = cmd;
        }
    }

    tau = tau_grav + tau_pd;
    return tau;

}


void initSim(Model::Robot& robot){
    sim_state.init(robot.dof);
    sim_config.dt     =  0.002;
    Dynamics::forward(robot, q_init);
}


int main(int argc, char** v){ 
    std::signal(SIGINT, signal_handler);
    std::signal(SIGABRT, signal_handler);
    std::signal(SIGSEGV, signal_handler);

    // import robot
    Model::Robot planar_leg = buildPlanarLeg();

    // init robot
    initSim(planar_leg);

    flg_run = true;

    // run sim environment
    th_env = std::this_thread(&run,this);

    // run the controller
    th_controller = std::this_thread(&runController, this);

    while(flg_run){
        std::this_thread::sleep_for(1);
    }

    std::cout<<"Simulation Ended"<<std::endl;




}

