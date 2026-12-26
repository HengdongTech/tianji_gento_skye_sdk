#include "controller.hpp"
#include <algorithm>
#include <stdexcept>
#include <cmath>

namespace wbc {
namespace {
void validate(const Poses& t) {
    for (auto& pose:t) {
        const auto r=pose.topLeftCorner<3,3>();
        if (!pose.allFinite() || (pose.row(3)-Eigen::RowVector4d(0,0,0,1)).cwiseAbs().maxCoeff()>1e-6 ||
            (r.transpose()*r-Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff()>1e-5 ||
            std::abs(r.determinant()-1)>1e-5)
            throw std::runtime_error("invalid TCP transform");
    }
}
}
Controller::Controller(const Vec& q, Robot& robot, Collision* collision, double cutoff)
    : omega_(360*rad*cutoff), solver(q,robot,collision) {
    if (!std::isfinite(cutoff) || cutoff<0 || cutoff>30) throw std::invalid_argument("invalid filter");
    Vec tol;
    tol.head<3>() << .005,rad,rad;
    tol.tail<14>().setConstant(1.5*rad); // Undo the solver margin only for the initial hardware range check.
    if (!q.allFinite() || (q.array() < (solver.limits.lo-tol).array()).any() ||
        (q.array() > (solver.limits.hi+tol).array()).any())
        throw std::runtime_error("start joints outside limits");
    Jacobian jac;
    robot.kinematics(q,start,jac);
    from_=to_=accepted=filtered=start;
}
double Controller::approach(const Poses& first,double now) {
    validate(first);
    auto [d,a]=distance(start,first);
    if (d>.30 || a>60*rad) throw std::runtime_error("first target too far from start");
    approaching_=true;
    from_=start;
    to_=accepted=first;
    begin_=now;
    duration_=std::max({3.,d/.08,a/(20*rad)});
    return duration_;
}
Poses Controller::interpolate(double now) const {
    double u=std::clamp((now-begin_)/duration_,0.,1.);
    if (approaching_) u=u*u*u*(10-15*u+6*u*u);
    return blend(from_,to_,u);
}
void Controller::set_target(const Poses& target,double now) {
    validate(target);
    auto [d,a]=distance(accepted,target);
    if (d>.25 || a>60*rad) throw std::runtime_error("target jump too large");
    if (!std::isfinite(now) || (arrival_ && now<=*arrival_)) throw std::runtime_error("non-increasing timestamp");
    from_=interpolate(now);
    to_=accepted=target;
    duration_=arrival_ ? std::clamp(now-*arrival_,dt,.2) : dt;
    begin_=now;
    arrival_=now;
    approaching_=false;
}
Vec Controller::step(double now) {
    if (!std::isfinite(now) || expired(now)) throw std::runtime_error("target expired or invalid time");
    const Poses target=interpolate(now);
    Poses previous=filtered;
    if (omega_>0) {
        const auto e=pose_error(previous,target);
        filter_velocity_+=dt*(omega_*omega_*e-std::sqrt(2.)*omega_*filter_velocity_);
        for(int i=0;i<2;++i) {
            filtered[i].topRightCorner<3,1>()+=dt*filter_velocity_.segment<3>(6*i);
            filtered[i].topLeftCorner<3,3>()=rot(dt*filter_velocity_.segment<3>(6*i+3))*previous[i].topLeftCorner<3,3>();
        }
    } else filtered=target;
    const Vec before=solver.q, velocity=solver.qd_prev;
    try {
        solver.step(filtered,previous);
        const Vec v=(solver.q-before)/dt;
        if (!v.allFinite() || !solver.qd_prev.allFinite() ||
            (v.array().abs()>solver.limits.speed.array()+1e-7).any() ||
            ((v-velocity).array().abs()>solver.limits.acc.array()*dt+1e-6).any())
            throw std::runtime_error("solver exceeded joint motion limits");
    } catch (...) {
        solver.q=before;
        solver.qd_prev=velocity;
        throw;
    }
    return solver.q;
}
bool Controller::brake() {
    auto& v=solver.qd_prev;
    if (v.cwiseAbs().maxCoeff()<1e-12) return false;
    v=v.array().sign()*(v.cwiseAbs()-solver.limits.acc*(solver.limits.brake_scale*dt)).cwiseMax(0.).array();
    solver.q+=dt*v;
    return true;
}
}
