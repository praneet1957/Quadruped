#ifndef MODEL
#define MODEL
#include <Eigen/Dense>
#include <vector>
#include <string>

namespace Model{
    enum class JointType {
        Revolute,
        Prismatic,
        Fixed,
        Free
    };

    struct Joint {
        int id;
        int parent_body_id;
        int child_body_id;
        int dof_idx;
        JointType type;

        std::string name;
        Eigen::Matrix4d T;            // T from child to parent p_T_c at q=0
        Utils::Twist screw_axis;      // [v,w]
        Eigen::Matrix4d T_curr;       // T from child to parent p_T_c

        double friction=0.0;          // F, T depending on the joint
        double q_min, q_max;          // range of q, need not be set 

    };

    struct Body {
        int id;
        double mass;
        std::string name;

        Eigen::Matrix3d I;           
        Eigen::Vector3d COM;         // x_, y_, z_
        Eigen::Vector3d dim;         // Dx, Dy, Dz

    };

    struct Site{
        Body body;
        Eigen::Matrix4d T            // in body frame
    };

    struct KinematicNode {
        int parent_body_id;          // -1 if root
        int joint_id;                // joint connecting this body to parent
    };

    struct Robot {
        int root_id;
        int dof;
        std::string name;    

        std::unordered_map<int, Body> bodies;  // the map between body id's and their struct
        std::unordered_map<int, Joint> joints; // the map between joint id's and their struct
        std::unordered_map<int, KinematicNode> graph;   // body_id → node
    };

    // TO:DO know a way to obtain max joint dof pose
 
    void rootToSiteChain(const Model::Robot &robot, const Site& site, std::vector<int> id_chain);

    void computeSpatialMatrix(const Model::Robot &robot, const int body_id, Eigen::Matrix<double,6,6>& I_spatial);

}











# endif 