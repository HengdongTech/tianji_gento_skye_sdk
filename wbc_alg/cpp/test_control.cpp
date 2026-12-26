// No ROS. Exercise fail-closed behavior on the same runner used for wall-clock replay.
#include "loop.hpp"
#include "collision.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace wbc;
namespace {
void check(bool ok,const char* message) {
    if (!ok) throw std::runtime_error(message);
}
template<typename F> void must_fail(F operation,const std::string& reason) {
    try {operation();}
    catch (const std::exception& e) {
        if(std::string(e.what()).find(reason)!=std::string::npos) return;
        throw;
    }
    throw std::runtime_error("expected error: "+reason);
}
void tracking_limits() {
    const State zero{Vec::Zero(),Eigen::Vector2d::Zero()};
    for (bool hold:{false,true}) {
        for (int i=0;i<19;++i) {
            const double limit=i==0 ? (hold ? .010 : .020) : (hold ? 5. : 10.)*rad;
            State sample=zero;
            double& value=i<17 ? sample.q[i] : sample.head[i-17];
            for (double sign:{-1.,1.}) {
                value=sign*limit;
                check_tracking(sample,zero,hold);
                check_tracking(zero,sample,hold);
                value=sign*std::nextafter(limit,std::numeric_limits<double>::infinity());
                must_fail([&]{check_tracking(sample,zero,hold);},"following error");
                must_fail([&]{check_tracking(zero,sample,hold);},"following error");
            }
            value=std::numeric_limits<double>::quiet_NaN();
            must_fail([&]{check_tracking(sample,zero,hold);},"invalid feedback");
            must_fail([&]{check_tracking(zero,sample,hold);},"invalid feedback");
        }
    }
}
enum class Fault { None, Feedback, Tracking, Moving, Switch, Publish, Restore, Stop, DoubleStop };
class Stub final: public Simulated {
    Fault fault;
public:
    int count=0;
    std::vector<int> modes;
    Stub(const State& start, Fault f): Simulated(start), fault(f) {}
    bool set_input(int mode) override {
        modes.push_back(mode);
        return !(mode==3 && fault==Fault::Switch) && !(mode==0 && fault==Fault::Restore);
    }
    State feedback(bool wait=false) override {
        auto s=Simulated::feedback(wait);
        if(count==4 && fault==Fault::Moving) s.q[0]+=.003;
        if(count==50 && fault==Fault::Feedback) throw std::runtime_error("missing feedback");
        if(count==50 && fault==Fault::Tracking) s.q[4]+=.2;
        if(count==695 && fault==Fault::Stop) stop_requests=1;
        if(count==695 && fault==Fault::DoubleStop) stop_requests=2;
        return s;
    }
    void send(const State& cmd) override {
        if(count==50 && fault==Fault::Publish) throw std::runtime_error("send error");
        ++count;
        Simulated::send(cmd);
    }
};
void faults(Options opt,Robot& model,Episode& ep) {
    opt.fixed=true;
    opt.seconds=1;
    const auto start=ep.initial;
    for(auto fault:{Fault::None,Fault::Feedback,Fault::Tracking,Fault::Moving,Fault::Switch,
                    Fault::Publish,Fault::Restore,Fault::Stop,Fault::DoubleStop}) {
        stop_requests=0;
        Controller c(start.q,model,nullptr,10);
        Trace trace;
        trace.allocate(opt,ep);
        Stub stub(start,fault);
        auto loop=[&]{run(opt,ep,c,stub,start,trace);};
        switch (fault) {
            case Fault::Feedback: must_fail(loop,"missing feedback"); break;
            case Fault::Tracking: must_fail(loop,"following error"); break;
            case Fault::Moving: must_fail(loop,"start moved"); break;
            case Fault::Switch: must_fail(loop,"set_input(3)"); break;
            case Fault::Publish: must_fail(loop,"send error"); break;
            case Fault::Restore: must_fail(loop,"RESTORE INPUT 0"); break;
            case Fault::DoubleStop: must_fail(loop,"second stop"); break;
            case Fault::Stop:
            case Fault::None:
                loop();
                check(trace.reason==(fault==Fault::Stop?"interrupted":"completed"),"unexpected termination");
                check(c.solver.qd_prev.cwiseAbs().maxCoeff()<1e-12,"brake incomplete");
                break;
        }
        if(fault==Fault::Moving) check(stub.modes.empty() && stub.count==4,"unexpected switch or command");
        else check(stub.modes==std::vector<int>({3,0}),"missing rollback");
        if(fault==Fault::Feedback || fault==Fault::Tracking || fault==Fault::Switch || fault==Fault::Publish)
            check(stub.count==50,"sent after failure");
        if(fault==Fault::DoubleStop) check(stub.count==695,"sent after second stop");
    }
    stop_requests=0;
}
}
int main(int argc,char** argv) {
    try {
        tracking_limits();
        if(argc==2 && std::string(argv[1])=="--tracking-only") {
            std::cout<<"Joint tracking checks passed (19 axes, hold and run)\n";
            return 0;
        }
        if(argc!=3) throw std::runtime_error("test_control MODELS EPISODE | --tracking-only");
        Robot robot(argv[1]);
        Episode ep(argv[2],robot);
        faults(Options{},robot,ep);
        Vec q=ep.initial.q;
        Controller c(q,robot,nullptr,10);
        auto target=c.start;
        target[0](1,3)+=.31;
        must_fail([&]{c.approach(target,0);},"too far");
        must_fail([&]{c.set_target(target,0);},"jump");
        target[0](1,3)=NAN;
        must_fail([&]{c.set_target(target,0);},"invalid");
        c.set_target(c.start,0);
        must_fail([&]{c.set_target(c.start,0);},"non-increasing");
        must_fail([&]{c.step(2.1);},"expired");
        q[0]=.1;
        must_fail([&]{Controller bad(q,robot,nullptr,10);},"limits");
        std::cout<<"Control fault tests passed\n";
    } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
