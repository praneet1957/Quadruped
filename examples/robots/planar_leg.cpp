#include "planar_leg.h"

std::atomic<bool> flg_run = false;
Utils::SimState sim_state;
Utils::SimConfig sim_config;
std::thread th_env;
std::thread th_controller;
std::thread th_visualizer;
Eigen::VectorXd control_input;
constexpr static int DOF = 8;  // 6 free + 1 hip + 1 ankle
Model::Robot<DOF> robot_leg;
std::mutex m_control;
std::mutex m_state;
Dynamics::RigidBodyDynamics<Model::Robot<DOF>> rbdl;
Utils::RK4Integrator integrator;
double MIN_TORQUE = -100.0;
double MAX_TORQUE =  100.0;


// Init poses of the Arm
double q_init_arr[DOF] = {0.0, 0.0, 1.1, 0.0, -M_PI/2, 0.0, 0.0, 0.0};
Eigen::VectorXd q_init = Eigen::Map<Eigen::VectorXd>(q_init_arr, DOF);

// desired joint configuration (initialized later to match robot DOF)
Eigen::VectorXd q_des = Eigen::VectorXd::Zero(DOF);

void signal_handler(int signal){
    flg_run = false;
}


void run() {
    int t_sleep_ms = static_cast<int>(sim_config.dt * 1000);
    Eigen::VectorXd tau;

    try {
        while (flg_run) {
            std::this_thread::sleep_for(
                std::chrono::milliseconds(t_sleep_ms)
            );

            // F_Ext should come for environment
            Eigen::MatrixXd F_ext = computeExternalTorques(robot_leg);

            // tau from the controller
            {
                std::lock_guard<std::mutex> lock(m_control);
                tau = control_input;
            }

            // sim state
            {
                std::lock_guard<std::mutex> lock(m_state);
            
                integrator.step(sim_state.q, 
                    sim_state.qdot, 
                    sim_state.qddot, 
                    tau,
                    F_ext,
                    [&](const Eigen::VectorXd& q,
                        const Eigen::VectorXd& qdot,
                        const Eigen::VectorXd& tau,
                        const Eigen::MatrixXd& F_ext){
                            return rbdl.forwardDynamics(q, qdot, tau, F_ext);
                    },
                    sim_config.dt);
            }
            sim_state.t    += sim_config.dt;
            sim_state.step += 1;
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
    Eigen::VectorXd q_local, qdot_local;

    try {
        while (flg_run) {
            std::this_thread::sleep_for(
                std::chrono::milliseconds(t_sleep_ms)
            );

            {
                std::lock_guard<std::mutex> lock(m_state);
                q_local    = sim_state.q;
                qdot_local = sim_state.qdot;
            }

            Eigen::VectorXd tau = computeControl(robot_leg,q_local, qdot_local, q_des);
            {
                std::lock_guard<std::mutex> lock(m_control);
                control_input = tau;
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


void runVisualizer(){

    int t_sleep_ms = 500; // 2 Hz
    Eigen::VectorXd q_local, qdot_local, qddot_local, tau_local;
    double t_local;
    int step_local;


    try {
        while (flg_run) {
            std::this_thread::sleep_for(
                std::chrono::milliseconds(t_sleep_ms)
            );

            {
                std::lock_guard<std::mutex> lock(m_state);
                q_local     = sim_state.q;
                qdot_local  = sim_state.qdot;
                qddot_local = sim_state.qddot;
                tau_local   = sim_state.tau;
                t_local     = sim_state.t;
                step_local  = sim_state.step;
            }

            Utils::SimState state{q_local, qdot_local, qddot_local, tau_local, t_local, step_local};
            std::cout << "  t="     << state.t
                      << "  knee="  << state.q[6]
                      << "  ankle=" << state.q[7]
                      << "  tau=["  << state.tau[6] << ", " << state.tau[7] << "]\n";
        }
    }
    catch (const std::exception& e) {
        std::cout << "Caught Exception: " << e.what() << std::endl;
    }
    catch (...) {
        std::cout << "Unknown Exception" << std::endl;
    }
}

template<typename RobotType>
Eigen::MatrixXd computeExternalTorques(const RobotType& robot){
    Eigen::MatrixXd F_ext = Eigen::MatrixXd::Zero(6,robot.bodies.size()+1);
    for (const auto& body_pair : robot.bodies ){
        F_ext.col(body_pair.first) = rbdl.computeContactSpatialForceOnBody(body_pair.first);
    }
    return F_ext;
}

template<typename RobotType>
Eigen::VectorXd computeControl(const RobotType& robot, const Eigen::VectorXd& q, const Eigen::VectorXd& qdot, const Eigen::VectorXd& q_des){
    Eigen::VectorXd tau_pd = Eigen::VectorXd::Zero(robot.dof);
    Eigen::VectorXd zeros  = Eigen::VectorXd::Zero(robot.dof);
    Eigen::MatrixXd F_ext = Eigen::MatrixXd::Zero(6,robot.bodies.size()+1);

    Eigen::VectorXd tau_grav  = rbdl.inverseDynamics(q, zeros, zeros, F_ext); 

    for (const auto& [id, joint] : robot.joints) {
        // free joint is unactuated — skip
        if (joint.type == Model::JointType::Free)  continue;
        if (joint.type == Model::JointType::Fixed) continue;

        const double Kp = 80.0;
        const double Kd =  8.0;

        for (int i = 0; i < joint.DOF; i++) {
            int idx = joint.dof_idx[i];

            double e   = q_des[idx]  - q[idx];
            double de  = 0.0         - qdot[idx];
            double cmd = Kp*e + Kd*de;

            // clamp to torque limit
            cmd = std::clamp(cmd, MIN_TORQUE, MAX_TORQUE);
            tau_pd[idx] = cmd;
        }
    }

    return tau_grav + tau_pd;

}


void initSim(Model::Robot<DOF>& robot){
    // initialize simulator state sized to robot DOF
    sim_state.init(robot.dof);
    sim_config.dt     =  0.002;
    // sensible default controller timestep (seconds)
    sim_config.control_dt = 0.01;

    // initialize world state and desired configuration
    sim_state.q     = Eigen::VectorXd::Zero(robot.dof);
    sim_state.qdot  = Eigen::VectorXd::Zero(robot.dof);
    if (q_init.size() == robot.dof) {
        sim_state.q = q_init;
    }
    q_des = sim_state.q;

    // initialize control input to zero with proper size
    control_input = Eigen::VectorXd::Zero(robot.dof);

    // set RBDL to the initial pose
    rbdl.forward(robot, q_init);
}


void stop(){
    if(th_controller.joinable()) th_controller.join();
    if(th_env.joinable()) th_env.join();
}


int main(int argc, char** v){ 
    std::signal(SIGINT, signal_handler);
    std::signal(SIGABRT, signal_handler);
    std::signal(SIGSEGV, signal_handler);

    // import robot
    robot_leg = buildPlanarLeg<DOF>();
    rbdl.init(robot_leg);

    // init robot
    initSim(robot_leg);

    flg_run = true;

    // run sim environment
    th_env = std::thread(run);

    // run the controller
    th_controller = std::thread(runController);

    // run the visualizer
    th_visualizer = std::thread(runVisualizer);

    while(flg_run){
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    }
    
    stop();

    std::cout<<"Simulation Ended"<<std::endl;




}

