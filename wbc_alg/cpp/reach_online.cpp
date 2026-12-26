#include "reach_stream.hpp"
#include <algorithm>
#include <sstream>

namespace {
using namespace reach570;

struct Tick {
    double t, gap, source;
    int phase;
    State command, feedback;
    double path_index;
};

struct Trace {
    std::vector<Solved> ik;
    std::vector<Tick> sent;
    int waits=0, requested=0;
    bool full=false;
    double max_delay=0;
    double max_step=0, max_acc=0;
    void save(const std::string& name,const std::string& reason,const std::string& mode) const {
        double gap=0, wall=0, peak=0, mean=0, mm=0, deg=0, adjust=0;
        int published=0;
        std::ofstream ticks,frames,out;
        for(auto p:{&ticks,&frames,&out}) p->exceptions(std::ios::failbit|std::ios::badbit);
        ticks.open("sent.csv");
        ticks<<"time_s,gap_ms,input_index,phase,feedback_ns";
        for(auto tag:{"cmd","feedback"}) for(int j=0;j<17;++j) ticks<<","<<tag<<j;
        ticks<<",head0,head1,feedback_head0,feedback_head1,path_index\n"<<std::setprecision(16);
        for(const auto& r:sent) {
            gap=std::max(gap,r.gap);
            if(r.phase==2) { wall+=r.gap; ++published; }
            ticks<<r.t<<','<<r.gap<<','<<r.source<<','<<r.phase<<','<<r.feedback.stamp_ns;
            for(auto s:{&r.command,&r.feedback}) for(double x:s->q) ticks<<','<<x;
            ticks<<','<<r.command.head[0]<<','<<r.command.head[1]<<','<<r.feedback.head[0]<<','<<r.feedback.head[1]<<','<<r.path_index<<'\n';
        }
        ticks.close();
        frames.open("ik.csv");
        frames<<"index,arrival_s,solve_ms,raw_mm,raw_deg";
        for(auto tag:{"raw","corrected"}) for(int j=0;j<17;++j) frames<<","<<tag<<j;
        for(int j=0;j<32;++j) frames<<",filtered"<<j;
        frames<<'\n'<<std::setprecision(16);
        for(const auto& f:ik) {
            peak=std::max(peak,f.ik.ms);
            mean+=f.ik.ms; mm=std::max(mm,f.mm); deg=std::max(deg,f.deg);
            adjust=std::max(adjust,(f.corrected-f.ik.raw).cwiseAbs().maxCoeff()/rad);
            frames<<f.ik.index<<','<<f.arrival<<','<<f.ik.ms<<','<<f.mm<<','<<f.deg;
            for(auto p:{&f.ik.raw,&f.corrected}) for(double x:*p) frames<<','<<x;
            for(const auto& T:f.ik.target) for(int j=0;j<16;++j) frames<<','<<T(j/4,j%4);
            frames<<'\n';
        }
        frames.close();
        std::ostringstream summary;
        summary<<"name="<<name<<" mode="<<mode<<" speed="<<(full?1.:.25)<<" reason="<<reason<<"\n"
               <<"online_ik="<<ik.size()<<"/"<<requested<<" solve_ms_mean_max="
               <<mean/std::max(size_t(1),ik.size())<<"/"<<peak
               <<" raw_max_mm_deg="<<mm<<"/"<<deg<<" correction_max_deg="<<adjust<<"\n"
               <<"sent="<<sent.size()<<" playback_ticks="<<published<<" waits="<<waits
               <<" max_arm_step_deg="<<max_step<<" max_acc_ratio="<<max_acc;
        if(mode!="--verify") summary<<" playback_s="<<wall/1000.<<" mean_publish_hz="
                                      <<(wall>0?1000.*published/wall:0.)<<" gap_max_ms="<<gap;
        if(full) summary<<" max_local_delay_ms="<<5*max_delay;
        if(full && mode!="--verify") {
            double begin=-1., end=-1.;
            for(const auto& r:sent) if(r.phase==2) {
                if(r.source==0) begin=r.t;
                if(r.source==requested-1 && end<0) end=r.t;
            }
            if(begin>=0 && end>begin) summary<<" input_span_s="<<end-begin;
        }
        summary<<'\n';
        out.open("result.txt"); out<<summary.str(); out.close();
        std::cout<<summary.str()<<std::flush;
    }
};

void home(const State& s,const Vec& recorded) {
    auto diff=(s.q-recorded).cwiseAbs().eval();
    require(s.q.allFinite() && s.head.allFinite() && diff[0]<=.02 &&
            diff.tail<16>().maxCoeff()<=5*rad && s.head.cwiseAbs().maxCoeff()<=5*rad,
            "return to recording Home first");
}

std::string run(Transport& io,Worker& worker,Robot& robot,Collision& collision,Trace& log,
                bool wall,const std::string& fault) {
    log.full=worker.full;
    log.requested=worker.count;
    log.ik.reserve(worker.count);
    log.sent.reserve(worker.count*6+2400);
    const State seed=io.feedback(true);
    home(seed,worker.recorded);
    worker.seed(seed.q);
    worker.ask();
    log.ik.push_back(accept(robot,collision,worker.take(true),0.));
    const auto start=io.feedback(true);
    home(start,worker.recorded);
    check_tracking(start,seed,true);
    auto first=log.ik.front().corrected;
    Checks checks(robot,collision,first);
    auto join=approach(start,first);
    checks.validate(join,true);
    Ep71Guard guard(robot,collision);
    guard.sample(start);
    State last=start;
    Vec velocity=Vec::Zero();
    auto epoch=Clock::now(), previous=epoch, due=epoch;
    auto elapsed=[&] {return std::chrono::duration<double>(Clock::now()-epoch).count();};
    auto publish=[&](const Vec& q,int phase,double index,double path_index=-1.) {
        if(wall) {
            due+=5ms;
            std::this_thread::sleep_until(std::max(due,previous+4ms));
            if(Clock::now()-due>=5ms) due=Clock::now();
        }
        require(stop_requests<2,"second stop request");
        const State f=io.feedback();
        check_tracking(f,last,phase==0);
        if(phase==0) require(((f.q-start.q).cwiseAbs()-checks.lim.speed*dt).maxCoeff()<=0,
                            "robot moved during initialization");
        guard.sample(f);
        Vec v=(q-last.q)/dt, a=(v-velocity)/dt;
        checks.motion(v,a,1.);
        checks.pose(q,std::clamp(last.q[1],0.,.001*rad));
        require(std::abs(q[0]-last.q[0])<=.0013 &&
                (q-last.q).tail<16>().cwiseAbs().maxCoeff()<=.013,"downstream step limit");
        require(log.sent.size()<log.sent.capacity(),"online log limit");
        require(!wall || Clock::now()-previous<=20ms,"over 20 ms stall, stale command withheld");
        require(stop_requests<2,"second stop request");
        State cmd{q,start.head};
        io.send(cmd);
        auto now=Clock::now();
        double gap=std::chrono::duration<double,std::milli>(now-previous).count();
        log.sent.push_back({elapsed(),gap,index,phase,cmd,f,path_index});
        last=cmd; velocity=v; previous=now;
        log.max_step=std::max(log.max_step,v.tail<14>().cwiseAbs().maxCoeff()*dt/rad);
        log.max_acc=std::max(log.max_acc,a.cwiseAbs().cwiseQuotient(checks.lim.acc).maxCoeff());
        require(!wall || gap<=20.,"over 20 ms send");
    };
    auto settle=[&](int phase) {
        Poses goal; Jacobian J;
        const Vec q=last.q;
        robot.kinematics(q,goal,J);
        guard.reset_settle();
        for(int k=0;k<400 && !stop_requests;++k) {
            publish(q,phase,phase==3?0:worker.count-1);
            if(guard.settled(goal) && k>=(phase==3?50:200)) return;
        }
        require(stop_requests,"start/end did not settle");
    };
    for(int i=0;i<50;++i) {
        require(!stop_requests,"interrupted before takeover");
        publish(start.q,0,-1);
    }
    require(!stop_requests,"interrupted before takeover");
    std::string reason="completed";
    std::exception_ptr failure;
    try {
        require(io.set_input(3),"set_input(3) failed");
        previous=due=Clock::now();
        CommandFilter filter(first,checks.lim,worker.full);
        double path_index=0;
        Vec left=first, right=first;
        int part=0, next=1, tail=0, extra=0;
        double index=-1;
        // Generate one candidate and check its stopping path before every send.
        // A failed producer or rejected candidate brakes from the last sent state.
        for(size_t j=1;j<join.size() && !stop_requests;++j) {
            Vec v=(join[j]-last.q)/dt;
            const auto near=collision.query(last.q,.06);
            if(!collision.stop_safe(last.q,v,checks.lim,near,.020,.005)) {
                reason="no safe stop during approach"; break;
            }
            publish(join[j],1,-1);
        }
        if(reason=="completed" && !stop_requests) settle(3);
        if(reason=="completed" && !stop_requests) {
            try {worker.ask();} catch(const std::exception& e) {reason=e.what();}
        }
        // At most one request in flight. A slower solve holds the interpolant
        // (no skipped frames, no batch catch-up). The watchdog still runs.
        while(!stop_requests && reason=="completed" && tail<filter.tail()) {
            Vec candidate;
            try {
                if(next<worker.count && part==substeps) {
                    if(!wall || worker.ready()) {
                        Solution sol=worker.take(!wall);
                        if(fault=="nan" && next==500) sol.raw[5]=NAN;
                        if(fault=="sequence" && next==500) sol.index++;
                        require(sol.index==next && sol.raw.allFinite(),"invalid IK sequence or data");
                        auto result=accept(robot,collision,sol,elapsed());
                        log.ik.push_back(result);
                        left=right; right=result.corrected;
                        part=0;
                        if(++next<worker.count) worker.ask();
                    } else ++log.waits;
                }
                if(next==worker.count && part==substeps) ++tail;
                part=std::min(substeps,part+1);
                double u=double(part)/substeps;
                index=next==1?0.:next-2+u;
                const Point step=filter.push({left+u*(right-left),index});
                path_index=step.source;
                log.max_delay=filter.max_delay;
                candidate=step.q;
                if(tail==filter.tail() && (candidate-right).cwiseAbs().maxCoeff()>1e-9) {
                    require(++extra<160,"filter did not settle");
                    --tail;
                }
                const Vec v=(candidate-last.q)/dt;
                checks.motion(v,(v-velocity)/dt,.70);
                checks.pose(candidate);
                auto near=collision.query(last.q,.06);
                require(collision.stop_safe(last.q,v,checks.lim,near,.020,.005),"unsafe stopping path");
            } catch(const std::exception& e) {reason=e.what(); break;}
            publish(candidate,2,index,path_index);
            if(fault=="interrupt" && index>=500) stop_requests=1;
        }
        if(reason=="completed" && !stop_requests) settle(5);
        if(stop_requests || reason!="completed") {
            if(stop_requests) reason="interrupted";
            for(int k=0;k<100 && velocity.cwiseAbs().maxCoeff()>1e-10;++k) {
                Vec q=last.q+dt*brake(velocity,checks.lim);
                publish(q,4,index);
            }
            for(int k=0;k<40;++k) publish(last.q,4,index);
        }
    } catch(...) {failure=std::current_exception();}
    try {require(io.set_input(0),"service rejected restore");}
    catch(const std::exception& e) {
        throw std::runtime_error(std::string("FAILED TO RESTORE INPUT 0: ")+e.what());
    }
    if(failure) std::rethrow_exception(failure);
    return reason;
}
int main_impl(int argc,char** argv) {
    const bool full=argc>=7 && std::string(argv[argc-2])=="--speed" && std::string(argv[argc-1])=="1";
    if(full) argc-=2;
    require(argc>=5 && argc<=7,"usage: reach_online ROOT NAME MODE MODELS [fake-seed] [fault] [--speed 1]");
    std::string root=argv[1], name=argv[2], mode=argv[3];
    bool live=mode=="--execute", observe=mode=="--observe";
    require(mode=="--verify" || mode=="--clock" || live || observe,"unknown mode");
    require(name=="flip71" || name=="000049" || name=="000001","unknown episode");
    require(!(live || observe) || argc==5,"no test options for ROS");
    std::signal(SIGINT,interrupt); std::signal(SIGTERM,interrupt); std::signal(SIGHUP,interrupt);
    std::cout<<"ONLINE Scheme5 + 570 mm | "<<(full?"1x":"0.25x")<<" | 50 Hz IK / 200 Hz output | gripper I/O OFF | "
             <<name<<" "<<mode<<std::endl;
#ifndef WBC_ROS2
    require(!live && !observe,"ROS disabled");
#endif
    Worker worker(root,name,full);
    worker.open(name);
    Robot robot(argv[4]);
    Collision model(argv[4]);
#ifdef WBC_ROS2
    if(observe) {
        auto io=make_ros_transport(true);
        const auto s=io->feedback(true);
        const Vec diff=(s.q-worker.recorded).cwiseAbs();
        std::cout<<"READ ONLY, Home difference mm/deg="<<diff[0]*1000<<"/"
                 <<diff.tail<16>().maxCoeff()/rad<<std::endl;
        home(s,worker.recorded);
        Ep71Guard(robot,model).sample(s);
        std::cout<<"Home snapshot OK\n";
        return 0;
    }
#endif
    require(!std::filesystem::exists("sent.csv") && !std::filesystem::exists("ik.csv") &&
            !std::filesystem::exists("result.txt"),"new log folder required");
    Trace log;
    std::string reason;
#ifdef WBC_ROS2
    if(live) {
        require(isatty(STDIN_FILENO) && isatty(STDOUT_FILENO),"interactive terminal required");
        Trial71 lock;
        std::string token="MOVE "+name+(full?" 1x":"");
        std::cout<<"真机将移动双臂和躯干。确认已回 NewHome、空载、全程净空、人员在运动范围外、有人掌握急停。\n"
                 <<"程序不检测外部障碍。输入 "<<token<<" 开始，其他输入取消。"<<std::endl;
        std::string answer;
        require(std::getline(std::cin,answer) && answer==token && !stop_requests,"cancelled");
        try {
            auto io=make_ros_transport(false,true);
            reason=run(*io,worker,robot,model,log,true,"");
        } catch(const std::exception& e) {reason=e.what();}
    } else
#endif
    {
        Fake fake(worker.recorded);
        if(argc>=6 && std::string(argv[5])!="-") {
            std::ifstream file(argv[5]);
            std::string row; std::getline(file,row);
            std::replace(row.begin(),row.end(),',',' ');
            std::istringstream data(row);
            for(double& x:fake.s.q) require(bool(data>>x),"expected 17 joint feedback values");
        }
        const std::string fault=argc==7?argv[6]:"";
        if(fault=="feedback") fake.fail=700;
        try {reason=run(fake,worker,robot,model,log,mode=="--clock",fault);}
        catch(const std::exception& e) {reason=e.what();}
        require(fake.mode==0 && (fake.count<=50 || fake.releases==1),"unreleased simulation input");
    }
    log.save(name,reason,mode);
    return reason=="completed"?0:1;
}
} // namespace
int main(int argc,char** argv) {
    try {return main_impl(argc,argv);}
    catch(const std::exception& e) {std::cerr<<"STOP: "<<e.what()<<std::endl; return 1;}
}
