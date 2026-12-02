#ifndef UTILS
#define UTILS

#include <Eigen/Dense>
#include <vector>
#include <string>
#include "lie.h"
#include "integrator.h"
#include <thread>
#include <iostream>
#include "sim.h"
#include <exception>
#include <unordered_set>

namespace Utils{

    inline Eigen::Matrix3d Rx(const double& angle){
        Eigen::Matrix3d Rx;
        Rx << 1,          0,           0,
            0,  cos(angle),  -sin(angle),
            0,  sin(angle),   cos(angle);
        return Rx;
    }


    inline Eigen::Matrix3d Ry(const double& angle){
        Eigen::Matrix3d Ry;
        Ry <<  cos(angle),  0,  sin(angle),
                        0,  1,           0,
              -sin(angle),  0,  cos(angle);
        return Ry;
    }


    inline Eigen::Matrix3d Rz(const double& angle){
        Eigen::Matrix3d Rz;
        Rz <<  cos(angle),  -sin(angle),  0,
               sin(angle),   cos(angle),  0,
                        0,            0,  1;
        return Rz;
    }

}


#endif
