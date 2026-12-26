// 200 Hz execution of precomputed Scheme5 + 570 mm plans. No online QP or gripper I/O.
#include "reach_common.hpp"
namespace {
using namespace reach570;
constexpr int pad = 100, divider = 4;
Path load(const std::string& name) {
    const int source = name=="flip71" ? 3121 : name=="000049" ? 5221 : name=="000001" ? 3585 : 0;
    require(source>0, "expected flip71, 000049 or 000001");
    const int n=(source-1)*divider+1+2*pad;
    std::ifstream in(name+".plan", std::ios::binary);
    std::string header;
    std::getline(in,header);
    require(header=="reach570-v1 "+name+" "+std::to_string(n)+" 100 4", "wrong plan header");
    Path plan(n);
    for (auto& q:plan)
        require(bool(in.read(reinterpret_cast<char*>(q.data()),sizeof(double)*17)) && q.allFinite(),
                "short or nonfinite plan");
    require(in.peek()==EOF,"extra plan data");
    return plan;
}

struct Row {
    double sent, gap, step;
    int phase;
    State cmd, feedback;
};

void save(const std::vector<Row>& rows,const std::string& name,const std::string& result) {
    std::ofstream out;
    out.exceptions(std::ios::failbit|std::ios::badbit);
    out.open("live.csv");
    out<<"time_s,gap_ms,plan_tick,phase,feedback_ns";
    for (auto k:{"cmd","feedback"}) for(int j=0;j<17;++j) out<<","<<k<<j;
    out<<",head0,head1,feedback_head0,feedback_head1\n"<<std::setprecision(16);
    for(const auto& r:rows) {
        out<<r.sent<<","<<r.gap<<","<<r.step<<","<<r.phase<<","<<r.feedback.stamp_ns;
        for(auto s:{&r.cmd,&r.feedback}) for(double x:s->q) out<<","<<x;
        out<<","<<r.cmd.head[0]<<","<<r.cmd.head[1]<<","<<r.feedback.head[0]<<","<<r.feedback.head[1]<<"\n";
    }
    out.close();
    out.open("result.txt");
    out<<"episode="<<name<<"\nreason="<<result<<"\nsamples="<<rows.size()<<"\n";
    out.close();
}

Vec sample(const Path& p,double s) {
    size_t i=std::min(size_t(s),p.size()-2);
    return p[i]+(s-i)*(p[i+1]-p[i]);
}

std::string replay(Transport& io, Robot& robot, Checks& checks, const Path& plan,
                   const State& start, std::vector<Row>& log, bool wall, int test_stop=-1) {
    const Path join=approach(start,plan.front());
    checks.validate(join,true);
    const double dec=checks.decrement();
    Ep71Guard guard(robot,checks.collision);
    guard.sample(start);
    log.reserve(plan.size()+join.size()+1800);
    State last=start;
    Vec v=Vec::Zero();
    auto origin=Clock::now(), due=origin, prev=origin;
    auto tick=[&](const Vec& q,int phase,double index) {
        if(wall) {
            due+=5ms;
            std::this_thread::sleep_until(std::max(due,prev+4ms));
            if(Clock::now()-due>=5ms) due=Clock::now();
        }
        require(stop_requests<2,"second stop request");
        State f=io.feedback();
        check_tracking(f,last,phase==0);
        if(phase==0) require(((f.q-start.q).cwiseAbs()-checks.lim.speed*dt).maxCoeff()<=0.,
                            "robot moved during initialization");
        guard.sample(f);
        Vec u=(q-last.q)/dt;
        checks.motion(u,(u-v)/dt,1.);
        require(std::abs(q[0]-last.q[0])<=.0013 && (q-last.q).tail<16>().cwiseAbs().maxCoeff()<=.013,
                "downstream step limit");
        require(log.size()<log.capacity(),"log capacity exceeded");
        if(phase==4) checks.pose(q,index<0?std::clamp(last.q[1],0.,.001*rad):0.);
        if(wall) require(Clock::now()-prev<=20ms,"over 20 ms stall, command withheld");
        require(stop_requests<2,"second stop request");
        State command{q,start.head};
        io.send(command);
        auto now=Clock::now();
        log.push_back({std::chrono::duration<double>(now-origin).count(),
                       std::chrono::duration<double,std::milli>(now-prev).count(),index,phase,command,f});
        v=u; last=command; prev=now;
        if(wall) require(log.back().gap<=20.,"over 20 ms send");
    };
    for(int i=0;i<50;++i) {
        require(!stop_requests,"interrupted before takeover");
        tick(start.q,0,-1);
    }
    require(!stop_requests,"interrupted before takeover");
    std::string reason="completed";
    std::exception_ptr error;
    try {
        require(io.set_input(3),"set_input(3) failed");
        prev=due=Clock::now();
        auto follow=[&](const Path& path,int phase) {
            double pos=0, rate=1;
            while(pos<path.size()-1) {
                if(phase==2 && test_stop>=0 && pos>=test_stop && !stop_requests) stop_requests=1;
                if(stop_requests) {
                    reason="interrupted";
                    rate=std::max(0.,rate-dec);
                }
                pos=std::min(double(path.size()-1),pos+rate);
                tick(sample(path,pos),stop_requests?4:phase,phase==2?pos:-1);
                if(rate==0) break;
            }
        };
        auto settle=[&](const Vec& q,int phase) {
            Poses goal; Jacobian J;
            robot.kinematics(q,goal,J);
            guard.reset_settle();
            for(int k=0;k<400;++k) {
                if(stop_requests) { reason="interrupted"; return; }
                tick(q,phase,phase==3?0.:double(plan.size()-1));
                if(guard.settled(goal) && k>=(phase==3?50:200)) return;
            }
            throw std::runtime_error(phase==3?"first pose not reached":"end pose not reached");
        };
        follow(join,1);
        if(!stop_requests) settle(plan.front(),3);
        if(!stop_requests) follow(plan,2);
        if(!stop_requests) settle(plan.back(),5);
        if(stop_requests) {
            reason="interrupted";
            for (int j=0;j<40;++j) tick(last.q,4,log.back().step);
        }
    } catch(...) {error=std::current_exception();}
    try {require(io.set_input(0),"service rejected restore");}
    catch(const std::exception& e) {
        throw std::runtime_error(std::string("FAILED TO RESTORE INPUT 0: ")+e.what());
    }
    if(error) std::rethrow_exception(error);
    return reason;
}

void exercise(const Path& plan,Robot& robot,Checks& checks,bool wall) {
    const Vec home=plan.front();
    std::vector<Row> rows;
    Fake fake(home);
    fake.s.q[0]-=.003;
    fake.s.q[1]=1.2e-7;
    fake.s.q[4]+=.02;
    const State initial=fake.s;
    auto status=replay(fake,robot,checks,plan,initial,rows,wall);
    require(status=="completed" && fake.mode==0 && fake.releases==1 &&
            (fake.s.q-plan.back()).norm()<1e-12, "simulation did not finish");
    double peak=0; int at=0;
    for(size_t i=1;i<plan.size();++i) {
        double step=(plan[i]-plan[i-1]).tail<14>().cwiseAbs().maxCoeff();
        if(step>peak) {peak=step; at=i;}
    }
    double gap=0; for(const auto& row:rows) gap=std::max(gap,row.gap);
    std::cout<<"simulation completed, samples="<<rows.size()<<" max_gap_ms="<<gap<<std::endl;
    if(wall) return;
    Fake stop(home);
    rows.clear();
    const State rest=stop.s;
    require(replay(stop,robot,checks,plan,rest,rows,false,at)=="interrupted" &&
            stop.releases==1 && stop.mode==0 && rows.back().phase==4,"brake or release failed");
    stop_requests=0;
    rows.clear();
    Fake failure(home);
    failure.fail=700;
    try { replay(failure,robot,checks,plan,rest,rows,false); }
    catch(const std::exception& e) {
        require(std::string(e.what())=="injected feedback failure" && failure.releases==1 &&
                failure.mode==0 && failure.count==failure.fail,"feedback fault cleanup failed");
        std::cout<<"stop at peak and feedback failure checks passed\n";
        return;
    }
    throw std::runtime_error("missed injected failure");
}

int main_impl(int argc,char** argv) {
    require(argc==4,"usage: reach570 NAME MODE MODEL_DIR");
    const std::string name=argv[1], mode=argv[2];
    const bool live=mode=="--execute", observe=mode=="--observe";
    require(live || observe || mode=="--verify" || mode=="--clock","unknown mode");
    std::signal(SIGINT,interrupt); std::signal(SIGTERM,interrupt); std::signal(SIGHUP,interrupt);
    auto plan=load(name);
    Robot robot(argv[3]);
    Collision model(argv[3]);
    Checks checks(robot,model,plan.front());
    checks.validate(plan);
    std::cout<<name<<" reach=570 mm, filter=10 Hz, 0.25x, 200 Hz, gripper I/O OFF\n"
             <<"planned duration="<<(plan.size()-1)*dt<<" s, min body/hand mm="
             <<checks.body*1000<<"/"<<checks.hand*1000
             <<" max arm step deg="<<checks.peak_v.tail<14>().maxCoeff()*dt/rad
             <<" max speed/acc fractions="<<checks.peak_v.cwiseQuotient(checks.lim.speed).maxCoeff()
             <<"/"<<checks.peak_a.cwiseQuotient(checks.lim.acc).maxCoeff()<<std::endl;
    if(!observe && !live) {
        exercise(plan,robot,checks,mode=="--clock");
        return 0;
    }
#ifdef WBC_ROS2
    if(observe) {
        auto io=make_ros_transport(true);
        auto state=io->feedback(true);
        std::cout<<"READ ONLY joints="<<state.q.transpose()<<" head="<<state.head.transpose()<<std::endl;
        checks.validate(approach(state,plan.front()),true);
        std::cout<<"snapshot OK, no command sent\n";
        return 0;
    }
    require(isatty(STDIN_FILENO) && isatty(STDOUT_FILENO),"interactive terminal required");
    Trial71 lock;
    require(!std::filesystem::exists("live.csv") && !std::filesystem::exists("result.txt"),"new log folder required");
    std::cout<<"真机将移动双臂和躯干，头部保持，夹爪无读写。外部障碍物、人员和负载不在模型内。\n"
             <<"核实空载、净空、已回 Home、现场急停可用且有人看护。确认输入 MOVE "<<name<<" ，其他输入退出。"<<std::endl;
    std::string reply;
    require(std::getline(std::cin,reply) && reply=="MOVE "+name && !stop_requests,"cancelled");
    std::vector<Row> rows;
    std::string reason;
    try {
        auto io=make_ros_transport(false,true);
        const State start=io->feedback(true);
        reason=replay(*io,robot,checks,plan,start,rows,true);
    } catch(const std::exception& e) {reason=e.what();}
    std::cerr<<"reason="<<reason<<" samples="<<rows.size()<<std::endl;
    save(rows,name,reason);
    return reason=="completed"?0:1;
#else
    throw std::runtime_error("ROS disabled");
#endif
}
} // namespace
int main(int argc,char** argv) {
    try { return main_impl(argc,argv); }
    catch(const std::exception& e) { std::cerr<<"STOP: "<<e.what()<<std::endl; return 1; }
}
