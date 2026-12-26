#include "loop.hpp"
#include "collision.hpp"
#include "ep71_guard.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <numeric>
#include <stdexcept>
#ifdef WBC_ROS2
#include "ros_transport.hpp"
#include "trial71.hpp"
#include <unistd.h>
#endif

namespace wbc {
namespace {
void signal_stop(int) {stop_requests=stop_requests ? 2 : 1;}
double number(const std::string& str) {
    size_t end;
    double x=std::stod(str,&end);
    if (end!=str.size() || !std::isfinite(x) || x<=0) throw std::invalid_argument("expected positive finite number");
    return x;
}
Options parse(int argc,char** argv) {
    Options o;
    bool explicit_speed=false, explicit_clearance=false;
    for(int i=1;i<argc;++i) {
        std::string a=argv[i];
        auto value=[&]() {
            if (++i==argc) throw std::invalid_argument("missing value after "+a);
            return std::string(argv[i]);
        };
        if(a=="--model") o.model_dir=value();
        else if(a=="--log") o.log=value();
        else if(a=="--speed") { o.speed=number(value()); explicit_speed=true; }
        else if(a=="--source-hz") o.source_hz=number(value());
        else if(a=="--spin-us") {
            const double us=number(value());
            if (us>500 || std::floor(us)!=us) throw std::invalid_argument("spin must be 1..500 us");
            o.spin_us=static_cast<int>(us);
        }
        else if(a=="--seconds") o.seconds=number(value());
        else if(a=="--filter") o.cutoff=10;
        else if(a=="--filter-hz") o.cutoff=number(value());
        else if(a=="--fixed") o.fixed=true;
        else if(a=="--collision") o.collision=true;
#ifdef WBC_ROS2
        else if(a=="--execute") o.execute=true;
        else if(a=="--observe") o.observe=true;
        else if(a=="--full71" || a=="--staged71") o.full71=true;
        else if(a=="--flip71") o.flip71=true;
        else if(a=="--clearance-mm") {
            o.body_clearance_mm=number(value());
            o.hand_clearance_mm=number(value());
            explicit_clearance=true;
        }
#endif
        else if(!a.empty() && a[0]!='-' && o.episode.empty()) o.episode=a;
        else throw std::invalid_argument("unknown argument "+a);
    }
    if(o.model_dir.empty() || o.episode.empty() || o.speed>1 || o.cutoff>30 || o.source_hz>200)
        throw std::invalid_argument("usage: wbc_replay EPISODE --model DIR [--seconds N] [--filter] [--collision] [--speed S] [--spin-us 1..500] [--log new.csv] [--fixed]");
    if(o.observe && (o.execute || !o.log.empty() || o.fixed)) throw std::invalid_argument("--observe is read-only and exclusive");
    if(o.execute && (o.log.empty() || o.fixed)) throw std::invalid_argument("live needs a new log and wall clock");
    if(o.flip71 && !o.full71) throw std::invalid_argument("--flip71 requires guarded --full71");
    if(explicit_clearance && (!o.full71 || o.body_clearance_mm<20 || o.body_clearance_mm>300 ||
                               o.hand_clearance_mm<5 || o.hand_clearance_mm>300))
        throw std::invalid_argument("EP71 --clearance-mm expects body 20..300 and hand 5..300");
    if(o.full71 && (!o.execute || !explicit_speed || !o.collision || o.cutoff<=0 ||
                    o.source_hz!=30 || o.spin_us!=0))
        throw std::invalid_argument("EP71 requires explicit --speed, --execute, --filter and --collision");
    return o;
}
void write_csv(FILE* f, const Trace& trace) {
    std::fprintf(f,"time_s,sent_s,flags,step_ms,cpu_ms,work_ms,late_ms,stamp_ns");
    for(auto prefix:{"cmd","feedback"}) for(int i=0;i<17;++i) std::fprintf(f,",%s%d",prefix,i);
    std::fprintf(f,",head0,head1,feedback_head0,feedback_head1,ready_late_ms");
    for(int h=0;h<2;++h) for(int j=0;j<12;++j) std::fprintf(f,",target%d_%d",h,j);
    std::fprintf(f,"\n");
    for(auto& s:trace.samples) {
        std::fprintf(f,"%.12g,%.12g,%d,%.9g,%.9g,%.9g,%.9g,%lld",s.time,s.sent,s.flags,s.step_ms,
                     s.cpu_ms,s.work_ms,s.late_ms,s.feedback.stamp_ns);
        for(auto* state:{&s.command,&s.feedback}) for(double q:state->q) std::fprintf(f,",%.17g",q);
        for(auto* state:{&s.command,&s.feedback}) for(double q:state->head) std::fprintf(f,",%.17g",q);
        std::fprintf(f,",%.9g",s.ready_late_ms);
        for(auto& pose:s.target) for(int j=0;j<12;++j) std::fprintf(f,",%.17g",pose(j/4,j%4));
        std::fprintf(f,"\n");
    }
    if(std::fflush(f) || std::ferror(f)) throw std::runtime_error("failed writing log");
}
int report(const Trace& trace, Controller& c, Robot& model, bool fixed) {
    std::vector<double> times;
    double cpu=0,interval=0,prev=0,work=0,mm=0,deg=0;
    int wake_late=0, ready_missed=0;
    double late=0;
    Poses pose;
    Jacobian jac;
    for(auto& s:trace.samples) {
        if(s.flags!=8) times.push_back(s.step_ms);
        if(prev>0) interval=std::max(interval,(s.sent-prev)*1000.);
        prev=s.sent;
        wake_late+=s.late_ms>=5;
        ready_missed+=s.ready_late_ms>5;
        late=std::max(late,s.late_ms);
        work=std::max(s.work_ms,work);
        cpu=std::max(s.cpu_ms,cpu);
        model.kinematics(s.feedback.q,pose,jac);
        auto [d,a]=distance(pose,s.target);
        mm=std::max(mm,d*1000);
        deg=std::max(deg,a/rad);
    }
    std::cerr<<"reason="<<trace.reason<<" samples="<<trace.samples.size()<<" missed_ticks="<<ready_missed
             <<" pre_wait_missed="<<ready_missed<<" wake_late_ticks="<<wake_late<<" max_late_ms="<<late;
    if (trace.playback_started>=0)
        std::cerr<<" playback_start_s="<<trace.playback_started<<" final_target_s="<<trace.playback_finished;
    if (times.empty()) {std::cerr<<" no solver ticks\n";return 1;}
    std::sort(times.begin(),times.end());
    auto& w=c.solver;
    std::cerr<<" step_ms(mean/p99/max)="<<std::accumulate(times.begin(),times.end(),0.)/times.size()<<"/"
             <<times[static_cast<size_t>(.99*(times.size()-1))]<<"/"<<times.back()
             <<" cpu_max_ms="<<cpu<<" work_max_ms="<<work<<" send_gap_max_ms="<<interval
             <<" hand_max_mm/deg="<<mm<<"/"<<deg<<" qp_fail="<<w.fail1<<"/"<<w.fail2
             <<" col_active/stop="<<w.col_active<<"/"<<w.col_stop<<" acc_relaxed="<<w.acc_relaxed<<"\n";
    if(trace.reason!="completed") return 1;
    // ROBOT.md / run_robot.py: count lateness before wait. Wake latency,
    // total work and publication gaps are diagnostics only.
    if(!fixed && (ready_missed || times.back()>=5.)) {
        std::cerr<<"Timing thresholds missed (pre-wait lateness >5 ms or max step >=5 ms)\n"; return 2;
    }
    return 0;
}
}
int replay(int argc,char** argv) {
    const auto opt=parse(argc,argv);
    Robot robot(opt.model_dir);
    Episode ep(opt.episode,robot);
    if (opt.full71) {
        const size_t frames = opt.flip71 ? 469 : 1167;
        const double duration = opt.flip71 ? 15.600000381 : 11.754780725;
        if (ep.times.size()!=frames || std::abs(ep.times.back()-duration)>1e-8)
            throw std::runtime_error(opt.flip71 ? "expected complete MoveFlipOneNewHome 71"
                                                : "expected aligned MoveParcelNew 71");
    }
    std::unique_ptr<Collision> collision;
    if(opt.collision) collision=std::make_unique<Collision>(opt.model_dir);
    Trace trace;
    trace.allocate(opt,ep);
    std::unique_ptr<FILE,decltype(&std::fclose)> log(nullptr,&std::fclose);
    if(!opt.log.empty()) {
        log.reset(std::fopen(opt.log.c_str(),"wx"));
        if(!log) throw std::runtime_error("log must be a new writable file");
    }
    std::cerr<<(opt.execute?"LIVE":opt.observe?"READ ONLY":opt.fixed?"FIXED OFFLINE":"WALL CLOCK DRY RUN")
             <<" gripper I/O OFF; filter Hz="<<opt.cutoff<<" self-collision="<<opt.collision<<"\n";
    std::signal(SIGINT,signal_stop);
    std::signal(SIGTERM,signal_stop);
    std::unique_ptr<Transport> io;
#ifdef WBC_ROS2
    std::optional<Trial71> trial;
    if(opt.full71) trial.emplace();
    if(opt.observe) {
        io=make_ros_transport(true);
        const State measured=io->feedback(true);
        Controller c(measured.q,robot,collision.get(),opt.cutoff);
        const auto offset=distance(c.start,ep.targets.front());
        std::cout<<"feedback_ns="<<measured.stamp_ns<<" joints="<<measured.q.transpose()
                 <<" head="<<measured.head.transpose()<<" TCP_offset_mm/deg="
                 <<1000*offset.first<<"/"<<offset.second/rad<<"\n";
        if(collision) {
            auto query=collision->query(measured.q,.3);
            double body=.3,hand=.3;
            for(size_t i=0;i<query.ids.size();++i) {
                double& minimum=collision->hand(query.ids[i]) ? hand : body;
                minimum=std::min(minimum,query.distances[i]);
            }
            std::cout<<"model_min_body/hand_mm (capped at 300)="<<1000*body<<"/"<<1000*hand<<"\n";
        }
        return 0;
    }
    if(opt.execute) {
        if (opt.full71) {
            if (!isatty(STDIN_FILENO)) throw std::runtime_error("operator terminal required");
            std::cerr<<(opt.flip71 ? "MoveFlipOneNewHome" : "MoveParcelNew")<<" EP71 ";
            if (opt.seconds>0) std::cerr<<"up to "<<opt.seconds<<" s";
            else std::cerr<<"FULL";
            std::cerr<<" · "<<opt.speed<<"x · filter "<<opt.cutoff<<" Hz · body/hand clearance "
                     <<opt.body_clearance_mm<<"/"<<opt.hand_clearance_mm<<" mm\n"
                     <<"Joint tracking (22701ff) · TCP following error recorded for diagnostics\n"
                     <<"Both arms and body · no gripper control\n"
                     <<"Recorded hand displacements up to "<<(opt.flip71 ? "0.48" : "0.58")
                     <<" m. Confirm entire workspace clear, "
                     <<"no load, operator at physical emergency stop. Cancel if uncertain.\n";
        }
        std::cerr<<"Type MOVE to enable robot motion: "<<std::flush;
        std::string line;
        if(!std::getline(std::cin,line) || line!="MOVE" || stop_requests) throw std::runtime_error("cancelled");
        io=make_ros_transport(false,opt.full71);
    }
#endif
    if(!io) io=std::make_unique<Simulated>(ep.initial);
    State start=io->feedback(true);
    Controller c(start.q,robot,collision.get(),opt.cutoff);
    std::optional<Ep71Guard> guard;
    if (opt.full71) guard.emplace(robot,*collision,opt.body_clearance_mm,opt.hand_clearance_mm);
    try {run(opt,ep,c,*io,start,trace,guard ? &*guard : nullptr);}
    catch (const std::exception& e) {trace.reason=e.what();}
    io.reset();
    if(log) write_csv(log.get(),trace);
    const int code=report(trace,c,robot,opt.fixed);
#ifdef WBC_ROS2
    if(trial) trial->finish(opt,trace,code,c.solver.fail1,c.solver.fail2,c.solver.col_stop,c.solver.acc_relaxed);
#endif
    return code;
}
}
int main(int argc,char** argv) {
    try {return wbc::replay(argc,argv);}
    catch (const std::exception& e) {std::cerr<<e.what()<<"\n";return 1;}
}
