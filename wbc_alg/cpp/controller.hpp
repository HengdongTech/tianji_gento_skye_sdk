#pragma once
#include "solver.hpp"
#include "robot.hpp"
#include <optional>
namespace wbc {
class Controller {
    Poses from_, to_;
    Error filter_velocity_ = Error::Zero();
    double omega_, begin_=0, duration_=dt;
    std::optional<double> arrival_;
    bool approaching_=false;
    Poses interpolate(double now) const;
public:
    Solver solver;
    Poses start, filtered, accepted;
    Controller(const Vec& q, Robot& robot, Collision* collision, double cutoff);
    double approach(const Poses& first,double now);
    void set_target(const Poses& target,double now);
    bool stale(double now) const {return arrival_ && now-*arrival_>.2;}
    bool expired(double now) const {return arrival_ && now-*arrival_>2.;}
    Vec step(double now);
    bool brake();
};
}
