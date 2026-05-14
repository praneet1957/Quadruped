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
        float friction;              //  F, T depending on the joiny
        JointType type;
    }

    struct Body {
        Eigen::Matrix3d I;           
        Eigen::Vector3d COM;         // x_, y_, z_
        Eigen::Vector3d dim;         // Dx, Dy, Dz
        std::string name;
        float mass;
    }

    struct Robot {
        std::unordered_set<Body> components;
        std::unordered_set<Joint> joints;
        std::string name;    
        Eigen::Matrix4d T;         //  from world 
    }

}











# endif 