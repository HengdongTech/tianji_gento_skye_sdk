// Fixed-grid replay of the C++ WBC solver, or MuJoCo scoring of supplied IK solutions.
// All streams are little-endian doubles. The evaluator never opens a robot connection.
#include "solver.hpp"
#include "robot.hpp"
#include "collision.hpp"
#include <array>
#include <iostream>
#include <stdexcept>
using namespace wbc;
using Row4 = Eigen::Matrix<double,4,4,Eigen::RowMajor>;

static void read(double* ptr,int size) {
    if(!std::cin.read(reinterpret_cast<char*>(ptr),sizeof(double)*size))
        throw std::runtime_error("short fixture");
}
static void write(const double* ptr,int size) {
    std::cout.write(reinterpret_cast<const char*>(ptr),sizeof(double)*size);
}
static Poses poses() {
    Poses result;
    for(auto& p:result) {
        Row4 a;
        read(a.data(),16);
        p=a;
    }
    return result;
}
static void measure(Robot& robot, Collision& model,const Vec& q,const Poses& goal,const Poses& raw) {
    Poses hand;
    Jacobian jac;
    robot.kinematics(q,hand,jac);
    double metrics[10]{};
    int k=0;
    for(auto target : {&goal, &raw}) {
        const auto error=pose_error(hand,*target);
        for(int a=0;a<2;++a) {
            metrics[k++]=1000*error.segment<3>(6*a).norm();
            metrics[k++]=error.segment<3>(6*a+3).norm()/rad;
        }
    }
    metrics[8]=metrics[9]=.3;
    const auto pairs=model.query(q,.3);
    for(size_t i=0;i<pairs.ids.size();++i) {
        auto& d=metrics[8+model.hand(pairs.ids[i])];
        d=std::min(d,pairs.distances[i]);
    }
    write(metrics,10);
}
int main(int argc,char** argv) {
    try {
        if(argc!=4) throw std::runtime_error("usage: score MODELS N IK_COUNT");
        std::ios::sync_with_stdio(false);
        std::cin.tie(nullptr);
        const int n=std::stoi(argv[2]),count=std::stoi(argv[3]);
        Robot robot(argv[1]);
        Collision model(argv[1]);
        Vec start;
        read(start.data(),17);
        Solver solver(start,robot,&model);
        Poses prev;
        for(int i=0;i<n;++i) {
            const auto raw=poses(),goal=poses();
            const Vec v=solver.step(goal,i?prev:raw);
            prev=goal;
            write(solver.q.data(),17);
            write(v.data(),17);
            double counters[]={double(solver.fail1),double(solver.fail2),double(solver.col_active),
                               double(solver.col_stop),double(solver.acc_relaxed)};
            write(counters,5);
            measure(robot,model,solver.q,goal,raw);
            for(int s=0;s<count;++s) {
                Vec q;
                read(q.data(),17);
                measure(robot,model,q,goal,raw);
            }
        }
        if(std::cin.peek()!=EOF || !std::cout) throw std::runtime_error("invalid stream");
    } catch(const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 1;
    }
}
