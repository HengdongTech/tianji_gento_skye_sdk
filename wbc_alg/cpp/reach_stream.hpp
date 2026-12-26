#pragma once
#include "reach_worker.hpp"

namespace reach570 {
constexpr int substeps=4, width=34;

// Average joint commands and their source index together for diagnostics.
struct Point {
    Vec q;
    double source;
};
template<int N>
class Window {
    std::array<Point,N> ring;
    int k=0;
    Point sum;
public:
    explicit Window(const Vec& first):sum{N*first,0} { ring.fill({first,0}); }
    Point push(const Point& x) {
        sum.q+=x.q-ring[k].q;
        sum.source+=x.source-ring[k].source;
        ring[k]=x; k=(k+1)%N;
        return {sum.q/N,sum.source/N};
    }
};

class CommandFilter {
    static constexpr int pre=31, post=57, capacity=160;
    Window<width> slow_a, slow_b;
    Window<pre> before;
    Window<post> after;
    std::array<Point,capacity> path;
    int incoming=0;
    double cursor=0.;
    Vec budget;
    bool full;
public:
    double max_delay=0;
    CommandFilter(const Vec& first,const Limits& lim,bool full_speed):
        slow_a(first),slow_b(first),before(first),after(first),budget(.58*dt*lim.speed),full(full_speed) {
        path[0]={first,0};
        for(int j:{3,4,5,10,11,12}) budget[j]=std::min(budget[j],66*rad*dt);
    }
    int tail() const {return full?pre+post:2*width;}
    Point push(const Point& x) {
        if(!full) return slow_b.push(slow_a.push(x));
        ++incoming;
        require(incoming-int(cursor)<capacity,"full-speed interpolation backlog");
        path[incoming%capacity]=before.push(x);
        // One time coordinate for all 17 axes. Spend at most one joint-speed
        // budget per tick, with bounded recovery only on already arrived points.
        double end=std::min(double(incoming),cursor+1.+std::min(.10,.035*(incoming-cursor-1.)));
        double remaining=1.;
        while(cursor<end) {
            int j=int(cursor);
            auto delta=path[(j+1)%capacity].q-path[j%capacity].q;
            double rate=delta.cwiseAbs().cwiseQuotient(budget).maxCoeff();
            double to=std::min(end,j+1.);
            if(rate*(to-cursor)>remaining) {
                cursor+=remaining/rate;
                break;
            }
            remaining=std::max(0.,remaining-rate*(to-cursor));
            cursor=to;
        }
        max_delay=std::max(max_delay,incoming-cursor);
        int j=std::min(int(cursor),incoming-1);
        const auto& a=path[j%capacity];
        const auto& b=path[(j+1)%capacity];
        return after.push({a.q+(cursor-j)*(b.q-a.q),a.source+(cursor-j)*(b.source-a.source)});
    }
};

inline Vec separate(Collision& collision, const Vec& raw) {
    Vec q=raw;
    for(int iter=0;iter<4;++iter) {
        auto near=collision.query(q,.026);
        Vec change=Vec::Zero();
        for(size_t j=0;j<near.ids.size();++j) {
            auto g=near.gradients.row(j).transpose().eval();
            g.head<3>().setZero();
            for(int w:{8,9,15,16}) g[w]=0;
            double need=(collision.hand(near.ids[j])?.011:.025)-near.distances[j]-g.dot(change);
            if(need>1e-7) {
                require(g.squaredNorm()>1e-12,"no arm clearance direction");
                change+=need*g/g.squaredNorm();
            }
        }
        if(change.isZero(1e-12)) break;
        q+=change;
        require(q.allFinite() && (q-raw).cwiseAbs().maxCoeff()<=3*rad,"excessive clearance correction");
    }
    return q;
}

inline Vec brake(const Vec& v,const Limits& lim) {
    return v.array().sign()*(v.cwiseAbs()-lim.brake_scale*dt*lim.acc).cwiseMax(0.).array();
}

struct Solved {
    Solution ik;
    Vec corrected;
    double arrival, mm, deg;
};

inline Solved accept(Robot& robot, Collision& collision, const Solution& sol, double arrival) {
    Poses hand; Jacobian J;
    robot.kinematics(sol.raw,hand,J);
    const auto [d,r]=distance(hand,sol.target);
    require(std::isfinite(d) && std::isfinite(r) && d<=.001 && r<=.5*rad,"raw IK outside tolerance");
    return {sol,separate(collision,sol.raw),arrival,d*1000,r/rad};
}
} // namespace reach570
