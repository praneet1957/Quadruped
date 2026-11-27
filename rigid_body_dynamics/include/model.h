#ifndef MODEL
#define MODEL
#include "utilities.h"


// The axis frames are such that the revolute is assumed to be around z,
// and prismatic along x

namespace Model{
    enum class JointType {
        Revolute,
        Prismatic,
        Fixed,
        Free
    };

    struct ContactPoint {
        Eigen::Vector3d pos;                        // location in body frame
        int body_id;                                // attached body id

        bool operator==(const ContactPoint& other) const noexcept {
        return body_id == other.body_id &&
               pos[0] == other.pos[0] &&
               pos[1] == other.pos[1] &&
               pos[2] == other.pos[2];
        }
    };

    struct ContactPointHash {
        size_t operator()(const Model::ContactPoint& c) const noexcept {
            size_t h1 = std::hash<int>{}(c.body_id);
            size_t h2 = std::hash<double>{}(c.pos[0]);
            size_t h3 = std::hash<double>{}(c.pos[1]);
            size_t h4 = std::hash<double>{}(c.pos[2]);

            return h1 ^ (h2 << 1) ^ (h3 << 2) ^ (h4 << 3);
        }
    };

    struct Joint {
        int id;
        int parent_body_id;
        int child_body_id;
        int DOF;
        std::vector<int> dof_idx;
        JointType type;

        std::string name;
        Eigen::Matrix4d T;                          // T from child to parent p_T_c at q=0
        Eigen::MatrixXd screw_axis;                 // S = [[w,v]]
        Eigen::Matrix4d T_curr;                     // T from child to parent p_T_c
        Eigen::Matrix4d world_T_joint;              // T from joint to world frame
        Eigen::MatrixXd S;

        std::vector<double> friction;               // F, T depending on the joint
        std::vector<double> q_min, q_max;           // range of q, need not be set 
        std::vector<double> q;

        void update(const Eigen::VectorXd& q_val){
            T_curr = T;
            for(int i = 0; i < DOF; i++){
                q[i] = q_val[dof_idx[i]];
                T_curr =  T_curr * Utils::expMap(screw_axis.col(i), q[i]);
            }

            // S_i = Adj(P_i^-1) * screw_i,  P_i = exp(s_{i+1}q_{i+1})...exp(s_{n-1}q_{n-1})
            S.resize(6, DOF);
            Eigen::Matrix4d P = Eigen::Matrix4d::Identity();
            for(int i = DOF - 1; i >= 0; --i){
                S.col(i) = Utils::Adj(P.inverse()) * screw_axis.col(i);
                P = Utils::expMap(screw_axis.col(i), q[i]) * P;
            }
        }

    };

    struct Body {
        int id;
        double mass;
        std::string name;

        // body_origin = [0, 0, 0] at the COM of the body
        Eigen::Matrix3d I;           
        Eigen::Vector3d bb_dim;                     // Dx, Dy, Dz
        Eigen::Matrix4d joint_T_body;
        std::unordered_set<ContactPoint, ContactPointHash> contact_pts;

    };

    struct Site{
        int attached_body_id=-2;      
        Eigen::MatrixXd screw_axis;   // S = [[w,v]]
        Eigen::Matrix4d T;            // in body frame
    };

    struct KinematicNode {
        int parent_body_id;          // parent body id if root then root id
        int parent_joint_id;         // joint connecting this body to parent
        int child_joint_id;          // joint connecting this body to child
    };

    template<int DOF>
    struct Robot {
        int root_id;
        int last_body_id;
        constexpr static int dof = DOF;
        std::string name;    

        std::unordered_map<int, Body> bodies;  // the map between body id's and their struct
        std::unordered_map<int, Joint> joints; // the map between joint id's and their struct
        std::unordered_map<int, KinematicNode> graph;   // body_id → node
    };

    // TO:DO know a way to obtain max joint dof pose
    template<typename RobotType>
    void rootToSiteChain(const RobotType &robot, std::vector<int>& id_chain, const Site& site = Site());

    template<typename RobotType>
    void computeSpatialMatrix(const RobotType &robot, const int body_id, Eigen::Matrix<double,6,6>& I_spatial);

}

#include "model.hpp"









# endif 