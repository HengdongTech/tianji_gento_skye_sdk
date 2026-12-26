#include "loop.hpp"
#include "ep71_guard.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <stdexcept>
#include <thread>

namespace wbc {
volatile std::sig_atomic_t stop_requests=0;
namespace {
using Clock=std::chrono::steady_clock;
double seconds(Clock::duration d) {return std::chrono::duration<double>(d).count();}
double thread_ms() {
    timespec t{};
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID,&t)) throw std::runtime_error("thread clock error");
    return t.tv_sec*1000.+t.tv_nsec/1e6;
}
// Absolute deadlines. Never issue closely spaced catch-up commands after a stall.
class Pacer {
    Clock::time_point epoch=Clock::now(), deadline=epoch, last=epoch;
    bool fixed;
    std::chrono::microseconds spin;
    size_t ticks=0;
public:
    explicit Pacer(const Options& opt): fixed(opt.fixed),spin(opt.spin_us) {}
    void reset() {last=deadline=Clock::now();}
    double now() const {return fixed ? ticks*dt : seconds(Clock::now()-epoch);}
    bool wait(double& lateness, double& ready_late, double& discarded) {
        ++ticks;
        lateness=0;
        if (fixed) return true;
        deadline+=std::chrono::milliseconds(5);
        const auto due=std::max(deadline,last+std::chrono::milliseconds(4));
        ready_late=std::max(0.,seconds(Clock::now()-deadline)*1000.);
        std::this_thread::sleep_until(due-spin);
        // Optional bounded fine wait, local to this process. Never publish early.
        while (Clock::now()<due && stop_requests<2) {}
        auto current=Clock::now();
        lateness=std::max(0.,seconds(current-deadline)*1000.);
        bool ok=current-last<=std::chrono::milliseconds(20);
        if (!ok) discarded=1000.*seconds(current-last);
        if (lateness>=5.) deadline=current;
        last=current;
        return ok;
    }
};
}
// 22701ff scripts/tcp_ik/replay_wholebody_ik_v6.py::check_tracking.
// State stores lift at q[0], 16 angular joints and two head joints. No gripper I/O.
void check_tracking(const State& state,const State& command,bool start) {
    const Vec delta=(state.q-command.q).cwiseAbs();
    const double angle=(start ? 5. : 10.)*rad;
    if (!state.q.allFinite() || !state.head.allFinite() ||
        !command.q.allFinite() || !command.head.allFinite() ||
        delta[0]>(start ? .01 : .02) || delta.tail<16>().maxCoeff()>angle ||
        (state.head-command.head).cwiseAbs().maxCoeff()>angle)
        throw std::runtime_error("invalid feedback or excessive following error");
}
void Trace::allocate(const Options& opts, const Episode& ep) {
    double duration=ep.times.back()/opts.speed;
    if(opts.seconds>0) duration=std::min(duration,opts.seconds);
    // Reserve startup, approach, sampling, settling and worst-case brake time before takeover.
    const double count=std::ceil((duration+10+1/opts.source_hz)/dt);
    if (!std::isfinite(count) || count>1000000) throw std::runtime_error("episode too long, specify --seconds");
    samples.reserve(static_cast<size_t>(count));
}
void run(const Options& opt,const Episode& ep,Controller& c,Transport& io,
         const State& start,Trace& log, Ep71Guard* guard) {
    if (opt.full71 && !guard) throw std::logic_error("full playback requires feedback guard");
    if (guard) guard->sample(start);
    State last=start;
    // Controller::approach applies the upstream TCP limit to the measured start.
    const double approach=c.approach(ep.targets.front(),0);
    Pacer clock(opt);
    auto publish=[&](Sample& row) {
        if (log.samples.size()>=log.samples.capacity()) throw std::runtime_error("log capacity exceeded");
        const Vec step=(row.command.q-last.q).cwiseAbs();
        if (!step.allFinite() || step[0]>.0013 || step.tail<16>().maxCoeff()>.013 ||
            !row.command.head.allFinite() || (row.command.head-start.head).cwiseAbs().maxCoeff()>0)
            throw std::runtime_error("downstream step limit");
        bool ok=clock.wait(row.late_ms,row.ready_late_ms,log.discarded_interval_ms);
        if (stop_requests>1) throw std::runtime_error("second stop request");
        if (guard && !ok) throw std::runtime_error("over 20 ms stall, discarded stale command");
        io.send(row.command);
        row.sent=clock.now();
        last=row.command;
        log.samples.push_back(row);
        return ok;
    };
    for(int i=0;i<50;++i) {
        if (stop_requests) throw std::runtime_error("interrupted before takeover");
        Sample row{start,io.feedback(),c.start,clock.now(),0,0,0,0,0,8};
        check_tracking(row.feedback,start,true);
        if (guard) guard->sample(row.feedback);
        if (((row.feedback.q-start.q).cwiseAbs().array()>c.solver.limits.speed.array()*dt).any())
            throw std::runtime_error("start moved during initialization");
        if (!publish(row)) throw std::runtime_error("initialization stall");
    }
    if (stop_requests) throw std::runtime_error("cancelled before takeover");
    std::exception_ptr failure;
    try {
        if (!io.set_input(3)) throw std::runtime_error("set_input(3) failed");
        clock.reset();
        std::optional<double> origin, source, finished;
        double next=0;
        bool braking=false;
        while(true) {
            if (stop_requests>1) throw std::runtime_error("second stop request");
            const auto begin=Clock::now();
            State feedback=io.feedback();
            check_tracking(feedback,last);
            if (guard) guard->sample(feedback);
            double elapsed=clock.now();
            if (!origin) origin=elapsed;
            double now=elapsed-*origin;
            if (stop_requests && !braking) {log.reason="interrupted"; braking=true;}
            if (!braking && finished) {
                const bool at_end=!guard || guard->settled(c.accepted);
                if (now-*finished>=1. && at_end) braking=true;
                else if (guard && now-*finished>=1.8) {
                    braking=true;
                    log.reason="end pose not reached";
                }
            }
            if (!braking) {
                try {
                    if (!source && now>=approach) {
                        if (!guard || guard->settled(ep.targets.front())) {
                            source=now;
                            log.playback_started=elapsed;
                            if (guard) guard->reset_settle();
                        } else if (now>=approach+2.) {
                            throw std::runtime_error("first pose not reached, playback withheld");
                        }
                    }
                    if (source && !finished) {
                        double t=now-*source;
                        if (t+1e-9>=next) {
                            const double sample_t=opt.full71 && opt.seconds>0 ?
                                std::min(t,opt.seconds) : t;
                            c.set_target(ep.at(sample_t*opt.speed),now);
                            next=(std::floor(t*opt.source_hz)+1)/opt.source_hz;
                            if (t*opt.speed>=ep.times.back() || (opt.seconds>0 && t>=opt.seconds)) {
                                finished=now;
                                log.playback_finished=elapsed;
                            }
                        }
                    }
                } catch(const std::exception& e) {log.reason=e.what(); braking=true;}
            }
            const auto step_begin=Clock::now();
            const double cpu_begin=thread_ms();
            if (!braking) {
                try {c.step(now);}
                catch(const std::exception& e) {log.reason=e.what(); braking=true;}
            }
            if (braking && !c.brake()) break;
            const double cpu=thread_ms()-cpu_begin;
            const auto end=Clock::now();
            Sample row{{c.solver.q,start.head},feedback,c.filtered,elapsed,
                        1000*seconds(end-step_begin),cpu,1000*seconds(end-begin),0,0,
                        braking ? 4 : int(c.stale(now))};
            if (!publish(row)) {
                if (braking) throw std::runtime_error("stall during braking");
                log.reason="publisher stalled for over 20 ms";
                braking=true;
            }
        }
    } catch(...) {failure=std::current_exception();}
    // Roll back even after an ambiguous service timeout. No further sends on feedback/transport faults.
    try {
        if (!io.set_input(0)) throw std::runtime_error("service rejected request");
    } catch(const std::exception& e) {
        throw std::runtime_error(std::string("FAILED TO RESTORE INPUT 0: ")+e.what());
    }
    if (failure) std::rethrow_exception(failure);
}
}
