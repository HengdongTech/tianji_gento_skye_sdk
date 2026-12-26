#pragma once
#include "types.hpp"

namespace wbc {
class Robot;
class Collision;

// solver.py WBC with the 200 Hz, acceleration-limited default profile.
// The caller owns the model(s). One solver instance per control stream.
class Solver {
public:
    Solver(const Vec& start, Robot& robot, Collision* collision = nullptr);
    Vec step(const Poses& target, const Poses& target_prev);
    Vec q, qd_prev = Vec::Zero();
    Limits limits;
    int fail1 = 0, fail2 = 0, col_active = 0, col_stop = 0, acc_relaxed = 0;

private:
    using Task = Eigen::Matrix<double,12,1>;
    Robot& robot_;
    Collision* collision_;
    Vec preferred_, weights_, prev_acc_ = Vec::Zero();
    double guard_ = 0, singular_ = 0;
    Eigen::JacobiSVD<Mat> svd_;

    Vec manip_push(const Jacobian& J);
    Vec brake() const;
    bool solve_levels(const Jacobian& J, const Task& v, const Vec& lo, const Vec& hi,
                      const Mat& C, const V& d, const Vec& gradient, double smooth,
                      bool exact_box, Vec& result);
};
}
