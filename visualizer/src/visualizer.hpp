#include "visualizer.h"

using namespace Visualizer;

template<int DOF>
void TerminalVisualizer::init(const Model::Robot<DOF>& robot){
    id_chain.clear();
    if(site.attached_body_id == -2) {
        site.attached_body_id = robot.last_body_id;
        site.T                = Eigen::Matrix4d::Identity();
        site.screw_axis       = Eigen::MatrixXd::Zero(6,RobotType::dof);
    } 
    Model::rootToSiteChain(robot, site, id_chain);
}


template<int DOF>
void TerminalVisualizer::visualize(const Simstate& state, const Model::Robot<DOF>& robot){

    moveTo(1, 1);   // redraw from top — no flicker

    auto line = [](const std::string& s) {
        std::cout << s << "\033[K\n";   // \033[K clears to end of line
    };

    const int W = 55;
    std::string border(W, '─');

    // header
    line(Color::BOLD + Color::CYAN +
         "┌" + border + "┐" + Color::RESET);

    std::ostringstream hdr;
    hdr << "│  " << Color::BOLD << "Planar Leg Sim"
        << Color::RESET << "    t = "
        << Color::YELLOW << std::fixed << std::setprecision(3) << state.t
        << "s" << Color::RESET;
    line(hdr.str());

    line(Color::CYAN + "├" + border + "┤" + Color::RESET);
    // joint angles
    line("│  " + Color::BOLD + "Joint Angles" + Color::RESET);

    for (const auto& joint_id : id_chain) {
        const auto& joint = robot.joints.at(joint_id);
        
        double  q    = state.q[joint.dof_idx[0]];
        double  qdot = state.qdot[joint.dof_idx[0]];
        double  tau  = state.tau[joint.dof_idx[0]];
        {
            std::ostringstream s;
            string name = joint.name;
            s << "│  " << name << "  : "
            << Color::GREEN
            << bar(q, joint.q_min, joint.q_max)
            << Color::RESET
            << "  " << std::setw(7) << std::setprecision(3) << q
            << " rad";
            line(s.str());
        }
    }
    line("│");

    // joint velocities
    line("│  " + Color::BOLD + "Joint Velocities" + Color::RESET);
    for (const auto& joint_id : id_chain) {
        const auto& joint = robot.joints.at(joint_id);
        
        double  qdot = state.qdot[joint.dof_idx[0]];
        {
            std::ostringstream s;
            string name = joint.name;
            s << "│  " << name << "  : "
            << Color::BLUE
            << signedBar(qdot, 10.0)
            << Color::RESET
            << "  " << std::setw(7) << std::setprecision(3) << qdot
            << " rad/s";
            line(s.str());
        }
    }
    line("│");

    // torques
    line("│  " + Color::BOLD + "Torques" + Color::RESET);
    for (const auto& joint_id : id_chain) {
        const auto& joint = robot.joints.at(joint_id);
        
        double  tau  = state.tau[joint.dof_idx[0]];
        {
            std::ostringstream s;
            string name = joint.name;
            double frac = std::abs(tau) / joint.tau_max;
            std::string col = frac > 0.9 ? Color::RED :
                            frac > 0.7 ? Color::YELLOW : Color::GREEN;
            s << "│  " << name << "  : " << col
            << signedBar(tau, joint.tau_max)
            << Color::RESET
            << "  " << std::setw(7) << std::setprecision(2) << tau
            << " Nm";
            line(s.str());
        }
    }
    line("│");


    line(Color::CYAN + "├" + border + "┤" + Color::RESET);

    // leg diagram
    line("│  " + Color::BOLD + "Leg Diagram" + Color::RESET);
    auto diagram = legDiagram(d.q_knee, d.q_ankle);
    for (auto& row : diagram) {
        line("│    " + row);
    }

    line(Color::CYAN + "└" + border + "┘" + Color::RESET);
    line("  Press Ctrl+C to stop");

    std::cout.flush();
}

