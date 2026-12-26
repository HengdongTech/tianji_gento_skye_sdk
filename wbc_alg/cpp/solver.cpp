#include "solver.hpp"
#include "robot.hpp"
#include "collision.hpp"
#include "qp.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace wbc {
namespace {
constexpr int n = 17;
constexpr int wrists = 8;
constexpr double gamma_cbf = 20.;
constexpr double inf = std::numeric_limits<double>::infinity();

Limits make_limits() {
    Limits p;
    p.lo.head<3>() << .430, -60*rad, -28*rad;
    p.hi.head<3>() << .665, 0., 28*rad;
    p.speed.head<3>() << .25, 75*rad, 55*rad;
    p.acc.head<3>() << 1.5, 400*rad, 400*rad;
    p.C = Mat::Zero(wrists,n);
    for (int side = 0; side < 2; ++side) {
        const int j = 3 + 7 * side;
        p.lo.segment<7>(j) << -170, -98, -170, -145, -170, -60, -90;
        p.hi.segment<7>(j) <<  170,  98,  170,   60,  170,  60,  90;
        p.acc.segment<7>(j) << 450, 450, 900, 900, 900, 900, 900;
        p.C.block<4,2>(4*side, j+5) <<  1.025,  1,  1.025, -1,
                                        -1.025,  1, -1.025, -1;
    }
    p.lo.tail<14>().array() += 1.5;
    p.hi.tail<14>().array() -= 1.5;
    p.lo.tail<14>() *= rad;
    p.hi.tail<14>() *= rad;
    p.speed.tail<14>().setConstant(144*rad);
    p.acc.tail<14>() *= rad;
    return p;
}

double braking_bound(double h, double a) {
    const double transition = a / (gamma_cbf * gamma_cbf);
    return h <= transition ? gamma_cbf*h : std::sqrt(2*a*(h - .5*transition));
}

double normalized_motion(const Eigen::Matrix<double,12,1>& motion, double linear, double angular) {
    return std::max(std::max(motion.segment<3>(0).norm(), motion.segment<3>(6).norm()) / linear,
                    std::max(motion.segment<3>(3).norm(), motion.segment<3>(9).norm()) / angular);
}

// In addition to velocity bounds, constrain the stopping distance of each
// approaching pair and each coupled wrist. Keep the order used by DAQP in Python.
struct Rows {
    Mat C;
    V d;
    int stop_start = wrists;

    void append(const Query& query, const Collision& collision, const Vec& q,
                const Vec& qd, const Limits& p) {
        const int count = static_cast<int>(query.ids.size());
        stop_start = wrists + count;
        const Vec acc = p.brake_scale * p.acc;
        const Vec slope = (dt + qd.array().abs() / acc.array()).matrix();
        const Vec offset = (.5 * qd.array() * qd.array().abs() / acc.array()).matrix();
        C.conservativeResize(2*stop_start, n);
        d.conservativeResize(2*stop_start);
        int row = stop_start;
        for (int i = 0; i < count; ++i) {
            const double h = query.distances[i] - (collision.hand(query.ids[i]) ? .005 : .020);
            const auto normal = query.gradients.row(i);
            C.row(wrists+i) = -normal;
            d[wrists+i] = h > 0 ? gamma_cbf * h : std::max(5.*h, -.02);
            if (h > 0) {
                C.row(row) = -normal.array() * slope.transpose().array();
                d[row++] = h - normal.dot(offset);
            }
        }
        for (int i = 0; i < wrists; ++i) {
            C.row(row) = p.C.row(i).array() * slope.transpose().array();
            d[row++] = p.wrist_limit - p.C.row(i).dot(q) + p.C.row(i).dot(offset);
        }
        C.conservativeResize(row,n);
        d.conservativeResize(row);
    }

    // Infeasible push-out: still prevent closing and preserve all feasible
    // stopping rows. The nonlinear stop_safe check remains mandatory.
    void retry() {
        for (int i = wrists; i < stop_start; ++i) d[i] = std::max(0., d[i]);
        int tail = stop_start;
        for (int i = stop_start; i < d.size(); ++i) {
            if (d[i] < 0) continue;
            if (tail != i) {
                C.row(tail) = C.row(i);
                d[tail] = d[i];
            }
            ++tail;
        }
        C.conservativeResize(tail,n);
        d.conservativeResize(tail);
    }
};
} // namespace

Solver::Solver(const Vec& start, Robot& robot, Collision* collision)
    : q(start), limits(make_limits()), robot_(robot), collision_(collision),
      preferred_(start), svd_(12,n,Eigen::ComputeFullV) {
    if (!q.allFinite()) throw std::invalid_argument("non-finite WBC start");
    for (int j = 0; j < 3; ++j) preferred_[j] = std::clamp(q[j], limits.lo[j], limits.hi[j]);
    weights_.head<3>() << 12., 1., 1.;
    weights_.tail<14>().setConstant(.1);
}

Vec Solver::brake() const {
    Vec out;
    for (int j = 0; j < n; ++j) {
        const double amount = limits.brake_scale * limits.acc[j] * dt;
        out[j] = std::copysign(std::max(std::abs(qd_prev[j])-amount, 0.), qd_prev[j]);
    }
    return out;
}

Vec Solver::manip_push(const Jacobian& J) {
    Vec gradient = Vec::Zero();
    singular_ = 0;
    for (int side = 0; side < 2; ++side) {
        const int start = 3 + 7*side;
        const auto A = J.block<6,7>(6*side,start);
        const Eigen::Matrix<double,6,6> M = A*A.transpose();
        const Eigen::PartialPivLU<Eigen::Matrix<double,6,6>> lu(M);
        const double det = lu.determinant();
        const double m = std::sqrt(std::max(det, 0.));
        double s = std::clamp((.030-m)/.015, 0., 1.);
        s = s*s*(3.-2.*s);
        singular_ = std::max(singular_, s);
        if (det <= 1e-16 || s == 0) continue;
        const Eigen::Matrix<double,6,6> inv = lu.inverse();
        for (int j = 0; j < 7; ++j) {
            Eigen::Matrix<double,6,7> derivative;
            // Column k of the translational derivative is w_min x v_max.
            for (int k = 0; k < 7; ++k) {
                const auto omega = A.block<3,1>(3,std::min(j,k));
                derivative.block<3,1>(0,k) = omega.cross(A.block<3,1>(0,std::max(j,k)));
                if (k >= j) derivative.block<3,1>(3,k) = omega.cross(A.block<3,1>(3,k));
                else derivative.block<3,1>(3,k).setZero();
            }
            gradient[start+j] = m * (inv * derivative * A.transpose()).trace() * s / .04;
        }
    }
    return gradient;
}

bool Solver::solve_levels(const Jacobian& J, const Task& v, const Vec& lo, const Vec& hi,
                          const Mat& C, const V& d, const Vec& gradient, double smooth,
                          bool exact_box, Vec& result) {
    Mat A = J;
    Task task = v;
    for (int row : {0,6}) {
        A.middleRows(row,3) *= 10.;
        task.segment<3>(row) *= 10.;
    }
    // DAQP encodes simple box constraints in the first n bounds, with
    // no corresponding explicit rows of C.
    Mat H = A.transpose() * A;
    H.diagonal().array() += 1e-6 + smooth;
    V f = -A.transpose()*task - smooth*qd_prev;
    V lower(n+d.size()), upper(n+d.size()), first;
    lower.head(n) = lo;
    lower.tail(d.size()).setConstant(-inf);
    upper.head(n) = hi;
    upper.tail(d.size()) = d;
    if (!qp(H, f, C, upper, lower, first)) return false;
    result = first;

    // Null-space motion cannot trade away the first level TCP velocity.
    svd_.compute(A, Eigen::ComputeFullV);
    if (svd_.info() != Eigen::Success) throw std::runtime_error("WBC SVD failed");
    const auto& sv = svd_.singularValues();
    const int rank = static_cast<int>((sv.array() > 1e-6 * sv[0]).count());
    const auto N = svd_.matrixV().rightCols(n-rank);
    const Vec pref = 2.*(1.-singular_) * (preferred_-q);
    H = N.transpose() * (2. * weights_).asDiagonal() * N;
    f = N.transpose() * (weights_.cwiseProduct(2.*first-pref-qd_prev) - gradient);
    Mat B(n+d.size(), n-rank);
    B.topRows(n) = N;
    B.bottomRows(d.size()).noalias() = C*N;
    constexpr double relax = 1e-7;
    const double box_relax = exact_box ? 0. : relax;
    upper.head(n).array() = hi.array() - first.array() + box_relax;
    upper.tail(d.size()).array() = (d - C*first).array() + relax;
    lower.head(n).array() = lo.array() - first.array() - box_relax;
    V z;
    if (!qp(H, f, B, upper, lower, z)) {
        ++fail2;
        return true;
    }
    result.noalias() += N*z;
    return true;
}

Vec Solver::step(const Poses& target, const Poses& target_prev) {
    Poses poses;
    Jacobian J;
    robot_.kinematics(q, poses, J);
    const Task error = pose_error(poses, target_prev);
    const Task ff = pose_error(target_prev, target) / dt;
    if (!J.allFinite() || !error.allFinite() || !ff.allFinite())
        throw std::runtime_error("invalid WBC kinematics or task");
    Task fb = 40. * error;
    for (int i = 0; i < 12; i += 3) {
        const bool linear = (i % 6 == 0);
        const double cap = std::min(linear ? .3 : 1.,
                                    std::sqrt((linear ? 4. : 12.) * error.segment<3>(i).norm()));
        const double speed = fb.segment<3>(i).norm();
        if (speed > cap) fb.segment<3>(i) *= cap/speed;
    }
    const Task remainder = error - dt*fb;
    const double far = std::clamp((normalized_motion(error,.02,.2) - .5)/.5, 0., 1.);
    const double smooth = .01 + (10. - .01)*far;
    Task v = ff + fb;

    Rows rows{limits.C, V(wrists)};
    for (int i = 0; i < wrists; ++i) {
        const double h = limits.wrist_limit - limits.C.row(i).dot(q);
        rows.d[i] = braking_bound(h, 900*rad*limits.brake_scale);
    }
    Query query;
    if (collision_) {
        guard_ = std::max(0., guard_ - dt/.2);
        query = collision_->query(q,.15);
        rows.append(query, *collision_, q, qd_prev, limits);
    }

    // As in the Python solver, gentle mode uses last tick's singularity
    // weight. The current Jacobian influences the secondary task below.
    const double still = std::max(1.-far, singular_) *
                         std::clamp(2.-normalized_motion(ff,.01,.05), 0., 1.);
    const double gentle = std::max(guard_, still);
    Vec base_lo, base_hi, lo, hi;
    for (int j = 0; j < n; ++j) {
        const double max_v = limits.speed[j];
        const double a = limits.acc[j]*limits.brake_scale;
        base_lo[j] = std::clamp(-braking_bound(q[j]-limits.lo[j],a), -max_v, max_v);
        base_hi[j] = std::clamp(braking_bound(limits.hi[j]-q[j],a), -max_v, max_v);
        const double dv = limits.acc[j]*dt;
        double up = 1., down = 1.;
        if (gentle > 0.) {
            const double inc = dt/.1 + 2.*(1.-gentle);
            const double stop = -std::clamp(qd_prev[j]/dv, -1., 1.);
            up = std::clamp(std::max(prev_acc_[j]+inc, stop), 0., 1.);
            down = std::clamp(std::max(-prev_acc_[j]+inc, -stop), 0., 1.);
        }
        lo[j] = std::max(base_lo[j], qd_prev[j]-down*dv);
        hi[j] = std::min(base_hi[j], qd_prev[j]+up*dv);
        if (lo[j] > hi[j]) {
            ++acc_relaxed;
            const double feasible = std::clamp(qd_prev[j],base_lo[j],base_hi[j]);
            lo[j] = hi[j] = std::clamp(feasible,qd_prev[j]-dv,qd_prev[j]+dv);
        }
    }

    const Vec gradient = manip_push(J);
    Vec qd = Vec::Zero();
    bool have_solution = false, fallback = false, stopped = false;
    for (int pass = 0; pass < 2; ++pass) {
        if (pass) {
            robot_.kinematics(q+dt*qd, poses, J);
            const Task delta = pose_error(poses, target) - remainder;
            if (delta.cwiseAbs().maxCoeff() < 1e-6) break;
            v = J*qd + delta/dt;
        }
        Vec candidate;
        auto solve = [&] {
            return solve_levels(J, v, lo, hi, rows.C, rows.d, gradient, smooth, !fallback, candidate);
        };
        bool ok = solve();
        if (!ok && !fallback) {
            if (collision_) {
                rows.retry();
                ok = solve();
                if (!ok) {
                    ++fail1;
                    ++col_stop;
                    guard_ = 1.;
                    qd = brake();
                    have_solution = stopped = true;
                    break;
                }
            } else {
                ++acc_relaxed;
                fallback = true;
                lo = base_lo;
                hi = base_hi;
                ok = solve();
            }
        }
        if (!ok) {
            // A failed correction pass leaves the first pass in force.
            ++fail1;
            break;
        }
        qd = candidate;
        have_solution = true;
    }
    if (!have_solution) {
        prev_acc_.setZero();
        qd_prev.setZero();
        return Vec::Zero();
    }
    if (collision_) {
        for (int i = wrists; i < rows.d.size(); ++i) {
            if (rows.C.row(i).dot(qd) >= rows.d[i]-1e-6) {
                ++col_active;
                guard_ = 1.;
                break;
            }
        }
        if (!stopped && !collision_->stop_safe(q,qd,limits,query)) {
            qd = brake();
            ++col_stop;
            guard_ = 1.;
        }
    }
    if (!qd.allFinite()) throw std::runtime_error("non-finite QP result");
    q += dt*qd;
    prev_acc_ = (qd-qd_prev).array() / (limits.acc.array()*dt);
    qd_prev = qd;
    return qd;
}
} // namespace wbc
