#pragma once
#include "controller.hpp"
#include "episode.hpp"
#include <csignal>

namespace wbc {
struct Options {
    std::string episode, model_dir, log;
    bool fixed=false, execute=false, collision=false, observe=false, full71=false;
    bool flip71=false;
    int spin_us=0;
    double speed=.5, seconds=0, source_hz=30, cutoff=0;
    double body_clearance_mm=20, hand_clearance_mm=5;
};
class Transport {
public:
    virtual ~Transport()=default;
    virtual State feedback(bool wait=false)=0;
    virtual void send(const State& command)=0;
    virtual bool set_input(int mode)=0;
};
class Simulated : public Transport {
    State state;
public:
    explicit Simulated(State initial): state(initial) {}
    State feedback(bool) override {return state;}
    void send(const State& command) override {state=command;}
    bool set_input(int) override {return true;}
};
struct Sample {
    State command, feedback;
    Poses target;
    double time, step_ms, cpu_ms, work_ms, late_ms, sent;
    int flags;
    double ready_late_ms=0;
};
struct Trace {
    std::vector<Sample> samples;
    std::string reason="completed";
    double playback_started=-1, playback_finished=-1;
    double discarded_interval_ms=0;
    void allocate(const Options& opts, const Episode& ep);
};
extern volatile std::sig_atomic_t stop_requests;
// Compare against the captured start during initial hold, otherwise the last sent command.
void check_tracking(const State& state, const State& command, bool start=false);
class Ep71Guard;
void run(const Options& opts, const Episode& ep, Controller& c, Transport& io,
         const State& start, Trace& log, Ep71Guard* guard=nullptr);
}
