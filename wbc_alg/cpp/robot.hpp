#pragma once
#include "types.hpp"
#include <memory>
#include <string>
#include <mujoco/mujoco.h>
namespace wbc {
using Error = Eigen::Matrix<double,12,1>;
class Robot {
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data{nullptr, mj_deleteData};
    int pos[17], dof[17], bodies[2];
    Eigen::Matrix<double,6,Eigen::Dynamic,Eigen::RowMajor> scratch;
public:
    explicit Robot(const std::string& model_dir);
    void kinematics(const Vec& q, Poses& poses, Jacobian& J);
};
Error pose_error(const Poses& cur,const Poses& target);
Eigen::Matrix3d rot(const Eigen::Vector3d& v);
Poses blend(const Poses& a, const Poses& b, double u);
std::pair<double,double> distance(const Poses& a,const Poses& b);
}
