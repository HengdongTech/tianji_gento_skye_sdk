#pragma once
#include "loop.hpp"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>

namespace wbc {
// Exclude concurrent use of this executable. Previous results are diagnostic only.
class Trial71 {
    int lock=-1;
public:
    Trial71() {
        const auto path=std::filesystem::canonical("/proc/self/exe").parent_path()/"ep71.lock";
        lock=::open(path.c_str(), O_CREAT|O_RDWR|O_CLOEXEC,0600);
        if (lock<0 || flock(lock,LOCK_EX|LOCK_NB)!=0) {
            if (lock>=0) ::close(lock);
            throw std::runtime_error("another trial active or no access to trial directory");
        }
    }
    Trial71(const Trial71&)=delete;
    ~Trial71() {::close(lock);}
    void finish(const Options& opt,const Trace& log, int code, int fail1, int fail2,
                int col_stop, int relaxed) {
        double max_step=0, max_gap=0, prev=-1;
        size_t missed=0,wake=0;
        for (const auto& s:log.samples) {
            max_step=std::max(max_step,s.step_ms);
            if(prev>=0) max_gap=std::max(max_gap,(s.sent-prev)*1000.);
            prev=s.sent;
            missed+=s.ready_late_ms>5;
            wake+=s.late_ms>=5;
        }
        std::ofstream out;
        out.exceptions(std::ios::failbit | std::ios::badbit);
        out.open(opt.log+".result.txt");
        out<<"reason="<<log.reason<<"\nexit="<<code<<"\nspeed="<<opt.speed
           <<"\ntrajectory="<<(opt.flip71 ? "MoveFlipOneNewHome" : "MoveParcelNew")
           <<"\ntracking=joint_22701ff\nseconds_limit="<<opt.seconds<<"\nfilter_hz="<<opt.cutoff<<"\ncollision="<<opt.collision
           <<"\nbody_clearance_mm="<<opt.body_clearance_mm<<"\nhand_clearance_mm="<<opt.hand_clearance_mm
           <<"\nsamples="<<log.samples.size()
           <<"\nplayback_start_s="<<log.playback_started<<"\nfinal_target_s="<<log.playback_finished
           <<"\nstep_max_ms="<<max_step<<"\nmissed_ticks="<<missed<<"\nwake_late_ticks="<<wake
           <<"\nsend_gap_max_ms="<<max_gap<<"\ndiscarded_interval_ms="<<log.discarded_interval_ms
           <<"\nqp_fail="<<fail1<<"/"<<fail2<<"\ncol_stop="<<col_stop<<"\nacc_relaxed="<<relaxed<<"\n";
        out.close();
        std::cerr<<"EP71 result: "<<opt.log<<".result.txt\n";
    }
};
}
