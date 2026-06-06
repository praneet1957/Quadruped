#ifndef MODEL
#define MODEL
#include "utilities"


// The axis frames are such that the revolute is assumed to be around z,
// and prismatic along x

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
        double q;

        void update(const double& q_val = 0.0){
           q = q_val
           T_curr =  T * Utils::expMap(screw_axis, q);
        }

    };

    struct Body {
        int id;
        double mass;
        std::string name;

        // body_origin = [0, 0, 0] at the COM of the body
        Eigen::Matrix3d I;           
        Eigen::Vector3d bb_dim;      // Dx, Dy, Dz
        Eigen::Matrix4d T_joint_body;
    };

    struct Site{
        Body body;
        Eigen::Matrix4d T            // in body frame
    };

    struct KinematicNode {
        int parent_body_id;          // parent body id if root then root id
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