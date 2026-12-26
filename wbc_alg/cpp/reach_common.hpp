#pragma once
#include "ep71_guard.hpp"
#include "loop.hpp"
#include "trial71.hpp"
#ifdef WBC_ROS2
#include "ros_transport.hpp"
#endif
#include <chrono>
#include <cmath>
#include <iomanip>
#include <thread>

namespace reach570 {
using namespace wbc;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using Path = std::vector<Vec>;
inline void require(bool ok, const std::string& why) {
    if (!ok) throw std::runtime_error(why);
}
inline void interrupt(int) { if (stop_requests < 2) ++stop_requests; }

struct Checks {
    Limits lim;
    Collision& collision;
    double body=.3, hand=.3;
    Vec peak_v=Vec::Zero(), peak_a=Vec::Zero();
    Checks(Robot& robot, Collision& model, const Vec& first)
        : lim(Solver(first,robot).limits),collision(model) {
        // Match the narrower Scheme5 body and arm INI bounds.
        lim.lo[1]=-50*rad; lim.lo[2]=-24*rad; lim.hi[2]=24*rad;
        for (int j:{8,15}) { lim.lo[j]=-56.5*rad; lim.hi[j]=56.5*rad; }
    }
    void pose(const Vec& q,double pitch_ceiling=0.) {
        Vec excess=q-lim.hi;
        excess[1]-=pitch_ceiling;
        require(q.allFinite() && excess.maxCoeff()<=1e-9 && (lim.lo-q).maxCoeff()<=1e-9 &&
                (lim.C*q).maxCoeff()<=lim.wrist_limit+1e-9, "position or coupled wrist limit");
        auto near=collision.query(q,.06);
        for (size_t j=0;j<near.ids.size();++j) {
            const bool is_hand=collision.hand(near.ids[j]);
            double& gap=is_hand?hand:body;
            gap=std::min(gap,near.distances[j]);
            require(gap>=(is_hand?.005:.020), "planned self-clearance too small");
        }
    }
    void motion(const Vec& v,const Vec& a,double factor) const {
        require(v.allFinite() && a.allFinite() &&
                (v.cwiseAbs()-factor*lim.speed).maxCoeff()<=1e-8 &&
                (a.cwiseAbs()-factor*lim.acc).maxCoeff()<=1e-7, "speed or acceleration limit");
    }
    void validate(const Path& path,bool joining=false) {
        Vec old=path.front(),v=Vec::Zero();
        for (size_t i=0;i<=path.size();++i) {
            const Vec& q=path[std::min(i,path.size()-1)];
            try {
                if (stop_requests) throw std::runtime_error("cancelled");
                // A measured Home can have positive sub-millidegree encoder noise.
                // Only the join may monotonically return from that measured value.
                pose(q,joining?std::clamp(old[1],0.,.001*rad):0.);
                Vec next=(q-old)/dt, a=(next-v)/dt;
                motion(next,a,.70);
                peak_v=peak_v.cwiseMax(next.cwiseAbs());
                peak_a=peak_a.cwiseMax(a.cwiseAbs());
                v=next; old=q;
            } catch(const std::exception& e) {
                throw std::runtime_error("plan tick "+std::to_string(i)+" "+e.what());
            }
        }
    }
    double decrement() const {
        // During operator stop follow the same path. Piecewise linear sampling with
        // speed <= 1 uses at most the original peak acceleration plus |dr|*vmax/dt.
        return std::min(.04,(.25*dt*lim.acc.cwiseQuotient(peak_v.cwiseMax(1e-9))).minCoeff());
    }
};

inline Path approach(const State& initial,const Vec& first) {
    const Vec diff=first-initial.q;
    const double deg=diff.tail<16>().cwiseAbs().maxCoeff()/rad;
    std::cout<<"Home offset (lift mm / angle deg) "<<std::abs(diff[0])*1000<<" / "<<deg<<std::endl;
    require(initial.q.allFinite() && initial.head.allFinite() &&
            std::abs(diff[0])<=.020 && deg<=5., "return to the recording Home before starting");
    require(initial.head.cwiseAbs().maxCoeff()<=5*rad,"return head to forward Home");
    // No instantaneous correction of the measured start. Smooth, rest-to-rest.
    Path p;
    for(int k=0;k<=400;++k) {
        double u=k/400.;
        p.push_back(initial.q+u*u*u*(10+u*(-15+6*u))*diff);
    }
    return p;
}

// Synthetic closed loop exercises exactly the same take-over and return paths.
struct Fake : Transport {
    State s;
    int mode=0, releases=0, count=0, fail=-1;
    explicit Fake(const Vec& q):s{q,Eigen::Vector2d::Zero(),1000000000} {}
    State feedback(bool) override {
        s.stamp_ns+=5000000;
        if(count==fail) throw std::runtime_error("injected feedback failure");
        return s;
    }
    bool set_input(int x) override {mode=x; if(!x) ++releases; return true;}
    void send(const State& x) override {
        require(mode==3 || (s.q-x.q).norm()==0,"motion while idle");
        ++count; s.q=x.q; s.head=x.head;
    }
};

} // namespace reach570
