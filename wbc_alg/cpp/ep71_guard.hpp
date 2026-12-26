#pragma once
#include "episode.hpp"
#include "collision.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace wbc {
// These are application-specific software limits, not certified safety limits.
// Use measured poses to accept/reject playback. Do not reset the QP integrator.
class Ep71Guard {
    Robot& robot;
    Collision& collision;
    const double body_min, hand_min;
    long long stamp = -1, settled_since = -1;
    int good = 0;
    Poses measured;
public:
    Ep71Guard(Robot& r, Collision& c, double body_mm=20, double hand_mm=5)
        : robot(r), collision(c), body_min(body_mm/1000.), hand_min(hand_mm/1000.) {
        if (!(body_mm>=20 && body_mm<=300 && hand_mm>=5 && hand_mm<=300))
            throw std::invalid_argument("invalid EP71 feedback clearance");
    }
    void sample(const State& s) {
        if (s.stamp_ns <= 0 || s.stamp_ns < stamp)
            throw std::runtime_error("missing or reversed feedback timestamp");
        if (s.stamp_ns == stamp) return;
        stamp = s.stamp_ns;
        Jacobian jac;
        robot.kinematics(s.q,measured,jac);
        const auto query = collision.query(s.q,std::max(body_min,hand_min)+.001);
        for (size_t i=0;i<query.ids.size();++i)
            if (query.distances[i] < (collision.hand(query.ids[i]) ? hand_min : body_min))
                throw std::runtime_error(collision.hand(query.ids[i]) ?
                    "measured hand clearance below threshold" : "measured body clearance below threshold");
    }
    void reset_settle() { good=0; settled_since=last_good=-1; }
    bool settled(const Poses& target) {
        const auto [d,a]=distance(measured,target);
        if (d>.008 || a>1.5*rad) {reset_settle(); return false;}
        if (stamp!=last_good) {
            if (last_good<0 || stamp-last_good>40000000) {
                settled_since=stamp;
                good=0;
            }
            ++good;
            last_good=stamp;
        }
        return good>=10 && stamp-settled_since>=150000000;
    }
private:
    long long last_good=-1;
};
}
