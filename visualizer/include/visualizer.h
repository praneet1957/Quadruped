#ifndef VISUALIZER
#define VISUALIZER


#include "utilities.h"

// ── ANSI codes ────────────────────────────────────────────────
namespace Color {
    const std::string RESET   = "\033[0m";
    const std::string BOLD    = "\033[1m";
    const std::string RED     = "\033[31m";
    const std::string GREEN   = "\033[32m";
    const std::string YELLOW  = "\033[33m";
    const std::string BLUE    = "\033[34m";
    const std::string CYAN    = "\033[36m";
    const std::string WHITE   = "\033[37m";
    const std::string BG_DARK = "\033[40m";
}


namespace Visualizer {

    class TerminalVisualizer {
        public:
            TerminalVisualizer() = default;
            ~TerminalVisualizer() = default;

            template<int DOF>
            void visualize(const Simstate& state, const Model::Robot<DOF>& robot);

            template<int DOF>
            void init(const Model::Robot<DOF>& robot);

        private:
            std::vector<int> id_chain;

            // ── Cursor control ────────────────────────────────────────────
            inline void clearScreen()     { std::cout << "\033[2J\033[H";  }
            inline void moveTo(int r, int c) {
                std::cout << "\033[" << r << ";" << c << "H";
            }
            inline void hideCursor()      { std::cout << "\033[?25l"; }
            inline void showCursor()      { std::cout << "\033[?25h"; }

            // ── Bar chart — val in [min, max] ────────────────────────────
            inline std::string bar(double val, double min_val, double max_val,
                                int width = 20)
            {
                double frac = std::clamp((val - min_val) / (max_val - min_val), 0.0, 1.0);
                int    filled = static_cast<int>(frac * width);

                std::string b = "[";
                for (int i = 0; i < width; i++)
                    b += (i < filled) ? "█" : "░";
                b += "]";
                return b;
            }

            // ── Signed bar — centered at zero ────────────────────────────
            inline std::string signedBar(double val, double max_abs, int width = 20) {
                int half  = width / 2;
                double frac = std::clamp(std::abs(val) / max_abs, 0.0, 1.0);
                int filled = static_cast<int>(frac * half);

                std::string b = "[";
                if (val >= 0) {
                    for (int i = 0; i < half; i++)  b += "░";
                    for (int i = 0; i < filled; i++) b += "█";
                    for (int i = filled; i < half; i++) b += "░";
                } else {
                    for (int i = 0; i < half - filled; i++) b += "░";
                    for (int i = 0; i < filled; i++) b += "█";
                    for (int i = 0; i < half; i++) b += "░";
                }
                b += "]";
                return b;
            }

            // ── Leg diagram — 2D ASCII ────────────────────────────────────
            // q_knee, q_ankle in radians
            template<int DOF>
            inline std::vector<std::string> legDiagram(
                const Eigen::VectorXd& q,
                const Model::Robot<DOF>& robot,
                int canvas_w = 40,
                int canvas_h = 20)
            {
                std::vector<std::string> canvas(
                    canvas_h, std::string(canvas_w, ' '));

                auto setChar = [&](int r, int c, char ch) {
                    if (r >= 0 && r < canvas_h && c >= 0 && c < canvas_w)
                        canvas[r][c] = ch;
                };

                auto drawLine = [&](int r0, int c0, int r1, int c1, char ch) {
                    int steps = std::max(std::abs(r1-r0), std::abs(c1-c0));
                    if (steps == 0) { setChar(r0, c0, ch); return; }
                    for (int i = 0; i <= steps; i++) {
                        double t = static_cast<double>(i) / steps;
                        setChar(static_cast<int>(std::round(r0 + t*(r1-r0))),
                                static_cast<int>(std::round(c0 + t*(c1-c0))),
                                ch);
                    }
                };

                // ── Ground ────────────────────────────────────────────────
                int ground_r = canvas_h - 2;
                for (int c = 0; c < canvas_w; c++) setChar(ground_r, c, '=');

                constexpr double scale = 8.0;

                auto worldToCanvas = [&](const Eigen::Vector2d& p)
                    -> std::pair<int,int>
                {
                    int col = canvas_w / 2
                            + static_cast<int>(std::round(p.x() * scale));
                    int row = ground_r
                            - static_cast<int>(std::round(p.y() * scale));
                    return {row, col};
                };

                // ── Walk tree from root ───────────────────────────────────
                // For each body store its 2D world position
                // computed by chaining transforms from root
                std::unordered_map<int, Eigen::Vector2d> body_pos;
                std::unordered_map<int, double> body_angle;

                // seed root — position comes from free joint q[0..5]
                // x = q[0], z = q[2], pitch = q[4] for your [v;ω] convention
                body_pos[robot.root_id]   = Eigen::Vector2d(0.0, 0.0);
                body_angle[robot.root_id] = 0.0;

                // find body connected to root — that is the floating base
                for (const auto& [body_id, node] : robot.graph) {
                    if (node.parent_body_id == robot.root_id) {
                        const auto& joint = robot.joints.at(node.joint_id);

                        // free joint — extract x, z, pitch from qpos
                        double x     = 0.0, z = 0.0, pitch = 0.0;
                        if (joint.type == Model::JointType::Free) {
                            x     = q[joint.dof_idx[0]];   // tx
                            z     = q[joint.dof_idx[2]];   // tz
                            pitch = q[joint.dof_idx[4]];   // ry
                        }

                        body_pos[body_id]   = Eigen::Vector2d(x, z);
                        body_angle[body_id] = pitch;
                    }
                }

                // BFS from root — processes each body in kinematic order
                std::queue<int> bfs;

                // seed BFS with bodies attached to root
                for (const auto& [body_id, node] : robot.graph) {
                    if (node.parent_body_id == robot.root_id)
                        bfs.push(body_id);
                }

                while (!bfs.empty()) {
                    int parent_id = bfs.front();
                    bfs.pop();

                    Eigen::Vector2d parent_pos   = body_pos.at(parent_id);
                    double          parent_angle = body_angle.at(parent_id);

                    // draw parent joint marker
                    auto [pr, pc] = worldToCanvas(parent_pos);
                    char marker   = (parent_id == robot.graph.begin()->second.parent_body_id)
                                    ? 'O' : '*';
                    setChar(pr, pc, marker);

                    // find all children of this body
                    for (const auto& [child_id, node] : robot.graph) {
                        if (node.parent_body_id != parent_id) continue;

                        const auto& joint = robot.joints.at(node.joint_id);
                        const auto& body  = robot.bodies.at(child_id);

                        // link length from bounding box — longest dimension
                        double link_len = body.bb_dim.maxCoeff();

                        // joint angle — revolute adds to parent angle
                        double joint_angle = parent_angle;
                        if (joint.type == Model::JointType::Revolute &&
                            !joint.dof_idx.empty())
                        {
                            joint_angle += q[joint.dof_idx[0]];
                        }

                        // child position — parent + link along joint_angle
                        Eigen::Vector2d child_pos =
                            parent_pos +
                            link_len * Eigen::Vector2d(
                                std::cos(joint_angle),
                                std::sin(joint_angle));

                        body_pos[child_id]   = child_pos;
                        body_angle[child_id] = joint_angle;

                        // pick line character based on angle
                        double deg = std::fmod(
                            std::abs(joint_angle) * 180.0 / M_PI, 180.0);

                        char link_ch;
                        if      (deg < 22.5 || deg > 157.5) link_ch = '-';
                        else if (deg < 67.5)                 link_ch = '/';
                        else if (deg < 112.5)                link_ch = '|';
                        else                                 link_ch = '\\';

                        // draw link
                        auto [cr, cc] = worldToCanvas(child_pos);
                        drawLine(pr, pc, cr, cc, link_ch);

                        // draw child joint
                        // leaf body = foot → draw flat foot
                        bool is_leaf = true;
                        for (const auto& [bid, n] : robot.graph)
                            if (n.parent_body_id == child_id) { is_leaf = false; break; }

                        if (is_leaf) {
                            setChar(cr, cc-1, '_');
                            setChar(cr, cc,   '_');
                            setChar(cr, cc+1, '_');
                        } else {
                            setChar(cr, cc, '*');
                        }

                        // contact points on this body
                        for (const auto& cp : body.contact_pts) {
                            Eigen::Vector2d cp_world =
                                child_pos +
                                Eigen::Vector2d(cp.pos.x(), cp.pos.z());
                            auto [cpr, cpc] = worldToCanvas(cp_world);
                            setChar(cpr, cpc, 'x');
                        }

                        bfs.push(child_id);
                    }
                }

                return canvas;
            }


            






    }



}





#endif 