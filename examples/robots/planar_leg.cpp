#include "planar_leg.h"

std::atomic<bool> flg_run = false;
std::atomic<bool> flg_paused = false;
std::atomic<bool> flg_finished = false;
Utils::SimState sim_state;
Utils::SimConfig sim_config;
Utils::SimLog sim_log;          // q history, guarded by m_state; saved on exit
std::thread th_env;
std::thread th_controller;
Eigen::VectorXd control_input;
constexpr static int DOF = 8;  // velocities: 6 base twist + knee + ankle
constexpr static int NQ  = 9;  // config:     base [x y z qw qx qy qz] + knee + ankle
Model::Robot<DOF> robot_leg;
std::mutex m_control;
std::mutex m_state;
Dynamics::RigidBodyDynamics<Model::Robot<DOF>> rbdl;
Utils::RK4Integrator integrator;
double MIN_TORQUE = -1.0;
double MAX_TORQUE =  1.0;


// Init poses of the Arm
//                      x    y    z    qw   qx   qy   qz   knee ankle
double q_init_arr[NQ] = {0.0, 0.0, 1.1, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0};
Eigen::VectorXd q_init = Eigen::Map<Eigen::VectorXd>(q_init_arr, NQ);

// desired joint configuration (initialized later to match robot DOF)
double q_des_arr[NQ]  = {0.0, 0.0, 1.1, 1.0, 0.0, 0.0, 0.0, 0.4, 0.0};
Eigen::VectorXd q_des = Eigen::Map<Eigen::VectorXd>(q_des_arr, NQ);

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

            if (flg_paused || flg_finished) continue;

            // tau from the controller
            {
                std::lock_guard<std::mutex> lock(m_control);
                tau = control_input;
            }

            // sim state
            {
                std::lock_guard<std::mutex> lock(m_state);

                // Contact forces depend on (q, qdot), so they are recomputed
                // at every RK4 stage instead of being held fixed over the step.
                integrator.step(sim_state.q,
                    sim_state.qdot,
                    sim_state.qddot,
                    tau,
                    Eigen::MatrixXd(),   // contact is computed inside f
                    [&](const Eigen::VectorXd& q,
                        const Eigen::VectorXd& qdot,
                        const Eigen::VectorXd& tau,
                        const Eigen::MatrixXd& /*unused*/){
                            const Eigen::MatrixXd F_ext =
                                computeExternalTorques(robot_leg, q, qdot);
                            return rbdl.forwardDynamics(q, qdot, tau, F_ext);
                    },
                    sim_config.dt,
                    // q (9) and qdot (8) differ: the base moves on SE(3)
                    [&](const Eigen::VectorXd& q, const Eigen::VectorXd& v, double dt){
                        return Model::integrate(robot_leg, q, v, dt);
                    });
                sim_state.t    += sim_config.dt;
                sim_state.step += 1;
                sim_state.tau   = tau;
                sim_log.record(sim_state.t, sim_state.q);
                if (sim_state.t >= sim_config.sim_time) {
                    sim_state.t = sim_config.sim_time;
                    flg_finished = true;
                    flg_paused = true;
                }
            }
        }
    }
    catch (const std::exception& e) {
        std::cout << "Caught Exception: " << e.what() << std::endl;
        flg_run = false;
    }
    catch (...) {
        std::cout << "Unknown Exception" << std::endl;
        flg_run = false;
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

            if (flg_paused || flg_finished) continue;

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
        flg_run = false;
    }
    catch (...) {
        std::cout << "Unknown Exception" << std::endl;
        flg_run = false;
    }


}


void runVisualizer(){
    try {
        Visualizer::Visualizer visualizer;
        if (!visualizer.init("Quadruped - Planar Leg")) {
            std::cerr << "Failed to initialize the graphical visualizer\n";
            flg_run = false;
            return;
        }

        while (flg_run && !visualizer.shouldClose()) {
            Utils::SimState state;
            {
                std::lock_guard<std::mutex> lock(m_state);
                state = sim_state;
            }

            Visualizer::Scene scene =
                Visualizer::makeScene(state, robot_leg, rbdl.contact.ground_height);
            scene.finished = flg_finished;
            const Visualizer::Commands commands = visualizer.draw(scene);
            flg_paused = commands.paused || flg_finished;

            if (commands.reset_requested) {
                {
                    std::lock_guard<std::mutex> lock(m_state);
                    sim_state.q = q_init;
                    sim_state.qdot.setZero();
                    sim_state.qddot.setZero();
                    sim_state.tau.setZero();
                    sim_state.t = 0.0;
                    sim_state.step = 0;
                    flg_finished = false;
                    sim_log.clear();                       // plot only the latest run
                    sim_log.record(sim_state.t, sim_state.q);
                }
                {
                    std::lock_guard<std::mutex> lock(m_control);
                    control_input.setZero();
                }
            }
        }

        flg_run = false;

        // On exit: dump every q to CSV and a PNG plot (window must still be open)
        Utils::SimLog log;
        {
            std::lock_guard<std::mutex> lock(m_state);
            log = sim_log;
        }
        if (log.writeCsv("q_history.csv"))
            std::cout << "Saved q history to q_history.csv" << std::endl;
        if (visualizer.savePlot(log, "q_history.png"))
            std::cout << "Saved q plot to q_history.png" << std::endl;
    }
    catch (const std::exception& e) {
        std::cout << "Caught Exception: " << e.what() << std::endl;
        flg_run = false;
    }
    catch (...) {
        std::cout << "Unknown Exception" << std::endl;
        flg_run = false;
    }
}

template<typename RobotType>
Eigen::MatrixXd computeExternalTorques(const RobotType& robot, const Eigen::VectorXd& q, const Eigen::VectorXd& qdot){
    Eigen::MatrixXd F_ext = Eigen::MatrixXd::Zero(6,robot.bodies.size()+1);
    for (const auto& body_pair : robot.bodies ){
        F_ext.col(body_pair.first) = rbdl.computeContactSpatialForceOnBody(body_pair.first, q, qdot);
    }
    return F_ext;
}

template<typename RobotType>
Eigen::VectorXd computeControl(const RobotType& robot, const Eigen::VectorXd& q, const Eigen::VectorXd& qdot, const Eigen::VectorXd& q_des){
    Eigen::VectorXd tau_pd = Eigen::VectorXd::Zero(robot.dof);
    Eigen::VectorXd zeros  = Eigen::VectorXd::Zero(robot.dof);
    Eigen::MatrixXd F_ext = Eigen::MatrixXd::Zero(6,robot.bodies.size()+1);

    Eigen::VectorXd tau_grav  = rbdl.inverseDynamics(q, zeros, zeros, F_ext); 
    tau_grav.segment(0, 6).setZero(); // base is unactuated: no wrench on it

    for (const auto& [id, joint] : robot.joints) {
        // free joint is unactuated — skip
        if (joint.type == Model::JointType::Free)  continue;
        if (joint.type == Model::JointType::Fixed) continue;

        const double Kp =  10.0;
        const double Kd =  0.007;

        for (int i = 0; i < joint.DOF; i++) {
            const int qi = joint.q_idx + i;     // index into q
            const int vi = joint.dof_idx[i];    // index into qdot / tau

            double e   = q_des[qi]  - q[qi];
            double de  = 0.0        - qdot[vi];
            double cmd = Kp*e + Kd*de;

            // clamp to torque limit
            cmd = std::clamp(cmd, MIN_TORQUE, MAX_TORQUE);
            tau_pd[vi] = cmd;
        }
    }
    tau_pd.segment(0, 6).setZero(); // ignore free joint torques
    // std::cout << "tau_grav: " << tau_grav.transpose() << std::endl;

    return tau_grav + tau_pd;

}


void initSim(Model::Robot<DOF>& robot){
    // initialize simulator state sized to robot DOF
    sim_state.init(robot.nq, robot.dof);   // q has nq entries, qdot/tau have dof
    sim_config.dt     =  0.002;
    sim_config.sim_time = 10.0;
    // sensible default controller timestep (seconds)
    sim_config.control_dt = 0.01;

    // initialize world state and desired configuration
    if (q_init.size() != robot.nq)
        throw std::runtime_error("q_init must have robot.nq entries");
    sim_state.q = q_init;
    q_des = sim_state.q;

    // initialize control input to zero with proper size
    control_input = Eigen::VectorXd::Zero(robot.dof);

    // q history for the plot / CSV written on exit
    sim_log.names = Visualizer::coordinateNames(robot);
    sim_log.clear();
    sim_log.record(sim_state.t, sim_state.q);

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

    // GLFW event processing and the OpenGL context stay on the main thread.
    runVisualizer();
    
    stop();

    std::cout<<"Simulation Ended"<<std::endl;




}
