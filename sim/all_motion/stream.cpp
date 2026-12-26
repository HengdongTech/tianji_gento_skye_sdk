// Offline 1x replay of the Scheme5 + 570 mm publisher with recorded IK responses.
// Build from the repository root after building the existing non-ROS skye library:
// B=$PWD/wbc_alg/cpp/build
// O=$PWD/sim/out/all_motion
// M=$B/.venv/lib/python3.12/site-packages/mujoco
// c++ -std=c++17 -O3 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$O/frozen" -isystem /usr/include/eigen3 -isystem "$M/include" sim/all_motion/stream.cpp "$B/libskye.a" "$B/libdaqp.a" "$M"/libmujoco.so.* -Wl,-rpath,"$M" -lhdf5_serial_cpp -lhdf5_serial -o "$O/stream"
// stream MODEL_DIR INPUT.bin RESULT.json [first_failed_ik_index]
// INPUT.bin contains float64 LE seed[17] followed by N consecutive 50 Hz samples
// [raw[17], filtered[2,4,4]] in C array order. The first sample is index zero.
#if defined(WBC_ROS2) || __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "Requires a little-endian offline build"
#endif
#include "reach_stream.hpp"
#include <charconv>
#include <fstream>
#include <iostream>

namespace reach570 {
struct RecordedWorker {
    static constexpr bool full=true;
    Vec recorded;
    int count=0;
    std::ifstream file;
    int next=0, fail_index=-1;
    bool pending=false;

    RecordedWorker(const char* path,const char* failure) {
        static_assert(sizeof(double)==8);
        file.exceptions(std::ios::badbit|std::ios::failbit);
        file.open(path,std::ios::binary|std::ios::ate);
        const auto bytes=static_cast<std::streamoff>(file.tellg())-17*8;
        require(bytes>=49*8 && bytes%(49*8)==0 && bytes/(49*8)<=1000000,
                "invalid seed/frame file length");
        count=static_cast<int>(bytes/(49*8));
        if(failure) {
            const char* end=failure+std::char_traits<char>::length(failure);
            auto parsed=std::from_chars(failure,end,fail_index);
            require(parsed.ec==std::errc{} && parsed.ptr==end && fail_index>=0 && fail_index<count,
                    "expected a zero-based IK failure index within the supplied frame range");
        }
        file.seekg(0);
        file.read(reinterpret_cast<char*>(recorded.data()),17*8);
        require(recorded.allFinite(),"non-finite initial state");
    }
    void seed(const Vec& q) const { require(q==recorded,"seed mismatch"); }
    void ask() {
        require(!pending && next<count,"IK request out of sequence");
        pending=true;
    }
    Solution take(bool blocking) {
        require(blocking && pending,"virtual clock requires an outstanding request");
        // The online Python worker stops before publishing the failed SDK result.
        require(next!=fail_index,"IK failure or SDK timeout");
        std::array<double,49> a;
        file.read(reinterpret_cast<char*>(a.data()),sizeof(a));
        for(double v:a) require(std::isfinite(v),"non-finite IK response");
        Solution result{next++,0.,Eigen::Map<const Vec>(a.data()),{}};
        for(int h=0;h<2;++h)
            result.target[h]=Eigen::Map<const Eigen::Matrix<double,4,4,Eigen::RowMajor>>(a.data()+17+16*h);
        pending=false;
        return result;
    }
    // The included production launcher is never invoked. Reject its constructor
    // and real-time polling path to keep this adapter strictly offline.
    RecordedWorker(const std::string&,const std::string&,bool) { throw std::logic_error("no launcher"); }
    void open(const std::string&) const { throw std::logic_error("no launcher"); }
    bool ready() const { throw std::logic_error("no wall clock"); }
};
} // namespace reach570

// Compile the original run() with only the worker type substituted. The separate
// production entry point still compiles and is discarded by the linker.
#define Worker RecordedWorker
#define main unused_reach_main
#include "reach_online.cpp"
#undef main
#undef Worker

namespace {
struct Score {
    int matched=0, over=0;
    double mm=0., deg=0.;
};

// Match report_online.py: sample each integer IK target in the covered interval,
// interpolate joints (last command on a plateau), then recompute both TCPs.
Score score(const Trace& log,Robot& robot,bool path) {
    auto axis=[path](const Tick& r) {return path?r.path_index:r.source;};
    auto begin=std::find_if(log.sent.begin(),log.sent.end(),[](const Tick& t){return t.phase==2;});
    auto end=std::find_if(begin,log.sent.end(),[](const Tick& t){return t.phase!=2;});
    Score out;
    if(begin==end) return out;
    auto a=begin;
    for(const auto& solution:log.ik) {
        const double i=solution.ik.index;
        if(i>axis(end[-1])+1e-7) break;
        while(a+1<end && axis(a[1])<=i) ++a;
        Vec q=a->command.q;
        if(a+1<end && i>axis(*a)) {
            const double u=(i-axis(*a))/(axis(a[1])-axis(*a));
            q+=u*(a[1].command.q-a->command.q);
        }
        Poses hands;
        Jacobian jac;
        robot.kinematics(q,hands,jac);
        const auto [d,r]=distance(hands,solution.ik.target);
        ++out.matched;
        if(d>.001 || r>.5*rad) ++out.over;
        out.mm=std::max(out.mm,d*1000);
        out.deg=std::max(out.deg,r/rad);
    }
    return out;
}

void report(const char* path,const Trace& log,Robot& robot,const std::string& reason) {
    const auto aligned=score(log,robot,true), input=score(log,robot,false);
    int ticks=0;
    double delay=0;
    for(const auto& row:log.sent) if(row.phase==2) {
        ++ticks;
        delay=std::max(delay,(row.source-row.path_index)*20);
    }
    std::ofstream out;
    out.exceptions(std::ios::failbit|std::ios::badbit);
    out.open(path);
    out<<std::setprecision(17)<<std::boolalpha
       <<"{\"ok\":"<<(reason=="completed")
       <<",\"reason\":"<<std::quoted(reason)
       <<",\"requested\":"<<log.requested<<",\"accepted\":"<<log.ik.size()
       <<",\"sent\":"<<log.sent.size()<<",\"playback_ticks\":"<<ticks
       <<",\"max_delay_ms\":"<<log.max_delay*5<<",\"max_path_delay_ms\":"<<delay
       <<",\"max_acc_ratio\":"<<log.max_acc<<",\"max_arm_step_deg\":"<<log.max_step
       <<",\"matched\":"<<aligned.matched<<",\"over\":"<<aligned.over
       <<",\"max_mm\":"<<aligned.mm<<",\"max_deg\":"<<aligned.deg
       <<",\"input_matched\":"<<input.matched<<",\"input_over\":"<<input.over
       <<",\"input_max_mm\":"<<input.mm<<",\"input_max_deg\":"<<input.deg<<"}\n";
    out.close();
}
int replay(int argc,char** argv) {
    try {
        require(argc==4 || argc==5,"stream MODEL_DIR INPUT.bin RESULT.json [first_failed_ik_index]");
        RecordedWorker worker(argv[2],argc==5 ? argv[4] : nullptr);
        Fake io(worker.recorded);
        Robot robot(argv[1]);
        Collision collision(argv[1]);
        Trace log;
        std::string reason;
        try {reason=run(io,worker,robot,collision,log,false,"");}
        catch(const std::exception& e) {reason=e.what();}
        require(io.mode==0 && (io.count<=50 || io.releases==1),"unreleased simulation input");
        report(argv[3],log,robot,reason);
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 2;
    }
}
} // namespace

int main(int argc,char** argv) { return replay(argc,argv); }
