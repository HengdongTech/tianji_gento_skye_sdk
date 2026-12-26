#pragma once
#include "reach_common.hpp"
#include <array>
#include <cerrno>
#include <poll.h>
#include <sys/prctl.h>
#include <sys/socket.h>
#include <sys/wait.h>

namespace reach570 {
struct Solution {
    int index;
    double ms;
    Vec raw;
    Poses target;
};

// One request outstanding, bounded packets, never block while controlling ROS.
// The worker and its SDK subprocess run in a separate process group.
class Worker {
    pid_t pid=-1;
    int fd=-1, next=0;
    bool pending=false;
    Clock::time_point requested;
    void send_packet(const void* p, size_t n) const {
        require(send(fd,p,n,MSG_DONTWAIT | MSG_NOSIGNAL)==ssize_t(n),"IK worker unavailable");
    }
    void wait_packet(int milliseconds) const {
        pollfd p{fd,POLLIN,0};
        require(poll(&p,1,milliseconds)==1 && (p.revents&POLLIN),"IK initialization/response timeout");
    }
    template<size_t N> std::array<double,N> packet() const {
        std::array<double,N> a;
        auto bytes=recv(fd,a.data(),sizeof(a),MSG_DONTWAIT | MSG_TRUNC);
        require(bytes==sizeof(a),"IK worker EOF or invalid frame length");
        for (auto x:a) require(std::isfinite(x),"non-finite IK response");
        return a;
    }
public:
    const bool full;
    int count=0;
    Vec recorded;
    Worker(const std::string& root,const std::string& name,bool full_speed):full(full_speed) {
        int pipe[2];
        require(socketpair(AF_UNIX,SOCK_SEQPACKET,0,pipe)==0,"cannot create IK channel");
        const std::string channel=std::to_string(pipe[1]);
        auto script=root+"/wbc_alg/online_reach570.py";
        const auto python=std::getenv("PY");
        const auto parent=getpid();
        pid=fork();  // before creating any ROS context
        if(!pid) {
            if(setpgid(0,0) || prctl(PR_SET_PDEATHSIG,SIGTERM) || getppid()!=parent) _exit(125);
            close(pipe[0]);
            if(pipe[1]!=9) close(9); // launcher's interlock belongs to the publisher
            std::signal(SIGINT,SIG_DFL); std::signal(SIGTERM,SIG_DFL);
            execlp(python?python:"python3",python?python:"python3",script.c_str(),channel.c_str(),
                   root.c_str(),name.c_str(),full?"4":"1",static_cast<char*>(nullptr));
            _exit(127);
        }
        close(pipe[1]);
        if(pid<0) { close(pipe[0]); throw std::runtime_error("cannot fork IK worker"); }
        fd=pipe[0];
        setpgid(pid,pid);
    }
    Worker(const Worker&)=delete;
    ~Worker() {
        close(fd);
        for(int i=0;i<20;++i) {
            siginfo_t info{};
            if(!waitid(P_PID,pid,&info,WEXITED|WNOHANG|WNOWAIT) && info.si_pid) break;
            std::this_thread::sleep_for(5ms);
        }
        kill(-pid,SIGKILL);
        while(waitpid(pid,nullptr,0)<0 && errno==EINTR) {}
    }
    void open(const std::string& name) {
        wait_packet(20000);
        const auto a=packet<18>();
        const int samples=name=="flip71"?3121:name=="000049"?5221:name=="000001"?3585:0;
        const int stride=full?4:1;
        require(samples>0 && (samples-1)%stride==0,"invalid episode length");
        count=1+(samples-1)/stride;
        require(a[0]==count,"episode/worker mismatch");
        recorded=Eigen::Map<const Vec>(a.data()+1);
    }
    void seed(const Vec& q) {
        require(q.allFinite() && next==0 && !pending,"invalid initialization");
        send_packet(q.data(),sizeof(double)*17);
    }
    void ask() {
        require(!pending && next<count, "IK request out of sequence");
        uint32_t seq=next;
        send_packet(&seq,sizeof(seq));
        requested=Clock::now();
        pending=true;
    }
    bool ready() const {
        require(pending,"no pending IK request");
        require(Clock::now()-requested<=60ms,"online IK timeout");
        pollfd p{fd,POLLIN,0};
        const int n=poll(&p,1,0);
        require(n>=0 && (!n || (p.revents&POLLIN)),"IK worker disconnected");
        return n!=0;
    }
    Solution take(bool blocking) {
        require(pending,"unrequested IK frame");
        if(blocking) wait_packet(10000); // initialization and virtual-clock tests only
        const auto a=packet<51>();
        require(a[0]==next && a[1]>=0, "wrong IK sequence or time");
        Solution result{next++,a[1],Eigen::Map<const Vec>(a.data()+2),{}};
        for (int h=0;h<2;++h)
            result.target[h]=Eigen::Map<const Eigen::Matrix<double,4,4,Eigen::RowMajor>>(a.data()+19+16*h);
        pending=false;
        return result;
    }
};
} // namespace reach570
