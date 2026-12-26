#pragma once
#include <Eigen/Dense>
#include <array>
namespace wbc {
using Vec = Eigen::Matrix<double,17,1>;
using Mat = Eigen::MatrixXd;
using V = Eigen::VectorXd;
using Poses = std::array<Eigen::Matrix4d,2>;
using Jacobian = Eigen::Matrix<double,12,17>;
constexpr double dt = 0.005;
constexpr double rad = 3.14159265358979323846 / 180.;
struct Limits {
    Vec lo, hi, speed, acc;
    Mat C;
    double wrist_limit = 109*rad;
    double brake_scale = .9;
};
}
