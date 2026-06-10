#include "planar_leg.h"



std::atomic<bool> flg_run = false;


// Init poses of the Arm
Eigen::VectorXd q_init(0.0,0.0,1.1,0.0,-M_PI/2,0.0,0.0,0.0);
Utils::SimState sim_state;
Utils::SimConfig sim_config;
std::thread th_env;
std::thread th_controller;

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


            // tau from the controller


            sim_state.qddot = Dynamics::forwardDynamics(sim_state.q, sim_state.qdot, sim_state.tau, F_ext );
            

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





        }
    }
    catch (const std::exception& e) {
        std::cout << "Caught Exception: " << e.what() << std::endl;
    }
    catch (...) {
        std::cout << "Unknown Exception" << std::endl;
    }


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

