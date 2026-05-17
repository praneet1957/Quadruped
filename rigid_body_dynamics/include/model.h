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
    }

    struct Joint {
        Eigen::Vector3d axis;        // Ax_,Ay_,Az
        Eigen::Matrix4d T;           // T from child to parent p_T_c
        std::string name;
        std::string parent_body;
        std::string child_body;
        double friction;              //  F, T depending on the joiny
        JointType type;
    }

    struct Body {
        Eigen::Matrix3d I;           
        Eigen::Vector3d COM;         // x_, y_, z_
        Eigen::Vector3d dim;         // Dx, Dy, Dz
        std::string name;
        double mass;
    }

    struct Robot {
        std::unordered_set<Body> bodies;
        std::unordered_set<Joint> joints;
        std::string name;    
        Eigen::Matrix4d T;         //  from world 
        std::vector<int> robot_graph;  // parent to child structure
    }

    struct Site{
        Body body;
        Eigen::Vector3d pose;
        Eigen::Quaterion4d orientation;
    }
}











# endif 