#include "ros_transport.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <marvin_msgs/msg/jointcmd_arm.hpp>
#include <marvin_msgs/msg/jointcmd_body.hpp>
#include <marvin_msgs/msg/jointcmd_head.hpp>
#include <marvin_msgs/srv/int.hpp>
#include <marvin_msgs/srv/get_robot_faults.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int16_multi_array.hpp>
#include <algorithm>
#include <map>
#include <chrono>
#include <thread>

namespace wbc {
namespace {
using namespace std::chrono_literals;
using Arm=marvin_msgs::msg::JointcmdArm;
using Body=marvin_msgs::msg::JointcmdBody;
using Head=marvin_msgs::msg::JointcmdHead;
using Input=marvin_msgs::srv::Int;
using JointState=sensor_msgs::msg::JointState;
using Faults=marvin_msgs::srv::GetRobotFaults;
using Mode=std_msgs::msg::Int32;
using Status=std_msgs::msg::Int16MultiArray;

// This adapter owns its ROS context. Observation constructs only a subscriber.
class RosTransport final : public Transport {
    rclcpp::Node::SharedPtr node;
    rclcpp::executors::SingleThreadedExecutor executor;
    rclcpp::Subscription<JointState>::SharedPtr sub;
    rclcpp::Publisher<Arm>::SharedPtr left,right;
    rclcpp::Publisher<Body>::SharedPtr body;
    rclcpp::Publisher<Head>::SharedPtr head;
    rclcpp::Client<Input>::SharedPtr service;
    JointState::ConstSharedPtr last;
    std::vector<std::string> expected;
    const bool guarded;
    int source=-1, required_source=0;
    bool state_ok=false;
    std::chrono::steady_clock::time_point last_status{};
    rclcpp::Subscription<Mode>::SharedPtr mode_sub;
    rclcpp::Subscription<Status>::SharedPtr status_sub;
    void check_ownership() {
        if (source!=required_source || !state_ok || std::chrono::steady_clock::now()-last_status>3s)
            throw std::runtime_error("control source changed, robot mode invalid or status stale");
    }
    void preflight() {
        mode_sub=node->create_subscription<Mode>("/tj/control/input_mode",
            rclcpp::QoS(1).reliable().transient_local(),
            [this](Mode::ConstSharedPtr m) {source=m->data;});
        status_sub=node->create_subscription<Status>("/tj/info/robot_state",rclcpp::SensorDataQoS(),
            [this](Status::ConstSharedPtr m) {
                const auto& a=m->data;
                state_ok=a.size()>=5 && a[0]==2 && a[1]==2 && a[2]==1 && a[3]==1 && a[4]==1;
                last_status=std::chrono::steady_clock::now();
            });
        auto faults=node->create_client<Faults>("/tj/control/get_faults");
        if (!faults->wait_for_service(3s)) throw std::runtime_error("no fault service");
        auto future=faults->async_send_request(std::make_shared<Faults::Request>());
        if (executor.spin_until_future_complete(future,3s)!=rclcpp::FutureReturnCode::SUCCESS)
            throw std::runtime_error("fault service timeout");
        auto answer=future.get();
        if (!answer->success) throw std::runtime_error("fault service failed");
        std::map<std::string,int> wanted{{"left_arm",2},{"right_arm",2},{"body",1},{"head",1},{"lift",1}};
        for (const auto& f:answer->faults) {
            auto it=wanted.find(f.component);
            if (it==wanted.end()) continue;
            if (f.has_fault || f.state_error_code || f.commanded_state!=it->second ||
                f.current_state!=it->second ||
                std::any_of(f.servo_error_codes.begin(),f.servo_error_codes.end(),[](auto x){return x!=0;}))
                throw std::runtime_error("fault or wrong control mode: "+f.component);
            wanted.erase(it);
        }
        if (!wanted.empty()) throw std::runtime_error("incomplete component states");
        const auto limit=std::chrono::steady_clock::now()+3s;
        do {
            executor.spin_some();
            if (stop_requests) throw std::runtime_error("cancelled during preflight");
            if (source>=0 && last && last_status.time_since_epoch().count()!=0) break;
            std::this_thread::sleep_for(5ms);
        } while(std::chrono::steady_clock::now()<limit);
        check_ownership();
    }
    void check_publishers() {
        for (const auto* part:{"A","B","body","head"}) {
            const auto topic=std::string("/tj/control/user/joint_cmd_")+part;
            if (node->count_publishers(topic)!=1 || !node->count_subscribers(topic))
                throw std::runtime_error("unexpected ROS publishers or subscribers on "+topic);
        }
    }
public:
    explicit RosTransport(bool observe,bool guard):guarded(guard) {
        for(auto side:{"L","R"}) for(int i=1;i<=7;++i)
            expected.push_back("Joint"+std::to_string(i)+"_"+side);
        expected.insert(expected.end(),{"waist_joint_1","waist_joint_2","waist_joint_3","Head_J1_Joint","Head_J2_Joint"});
        node=std::make_shared<rclcpp::Node>(observe?"skye_wbc_observe":"skye_wbc_replay");
        sub=node->create_subscription<JointState>("/tj/joint_states",rclcpp::SensorDataQoS().keep_last(1),
            [this](JointState::ConstSharedPtr x){ last=std::move(x); });
        if(!observe) {
            left=node->create_publisher<Arm>("/tj/control/user/joint_cmd_A",10);
            right=node->create_publisher<Arm>("/tj/control/user/joint_cmd_B",10);
            body=node->create_publisher<Body>("/tj/control/user/joint_cmd_body",10);
            head=node->create_publisher<Head>("/tj/control/user/joint_cmd_head",10);
            service=node->create_client<Input>("/tj/control/set_input");
        }
        executor.add_node(node);
        if (guarded) preflight();
    }
    ~RosTransport() override {rclcpp::shutdown();}
    State feedback(bool wait) override {
        const auto deadline=std::chrono::steady_clock::now()+5s;
        do {
            executor.spin_some();
            if (guarded) check_ownership();
            if(last) {
                auto stamp=rclcpp::Time(last->header.stamp);
                const auto age=(node->now()-stamp).seconds();
                if(age>=-.01 && age<=(guarded?.04:.1)) {
                    if(last->name!=expected || last->position.size()!=19)
                        throw std::runtime_error("unexpected /tj/joint_states layout");
                    const auto& p=last->position;
                    State s;
                    s.q.head<3>() << p[14],p[15],p[16];
                    s.q.tail<14>()=Eigen::Map<const Eigen::Matrix<double,14,1>>(p.data());
                    s.head << p[17],p[18];
                    s.stamp_ns=stamp.nanoseconds();
                    if(!s.q.allFinite() || !s.head.allFinite()) throw std::runtime_error("non-finite feedback");
                    return s;
                }
            }
            if(!wait || stop_requests) break;
            std::this_thread::sleep_for(2ms);
        } while(std::chrono::steady_clock::now()<deadline);
        throw std::runtime_error("missing/stale joint feedback");
    }
    bool set_input(int mode) override {
        if(!service || !service->wait_for_service(5s) || (mode!=0 && stop_requests)) return false;
        if (guarded) {
            executor.spin_some();
            if (mode==3) {
                check_ownership();
                check_publishers();
            } else if (source!=3 && source!=0) {
                throw std::runtime_error("another source active, refusing to override it");
            }
        }
        auto req=std::make_shared<Input::Request>();
        req->data=mode;
        auto response=service->async_send_request(req);
        if(executor.spin_until_future_complete(response,5s)!=rclcpp::FutureReturnCode::SUCCESS) return false;
        if (!response.get()->success) return false;
        if (guarded) {
            const auto until=std::chrono::steady_clock::now()+500ms;
            while (source!=mode && std::chrono::steady_clock::now()<until) {
                executor.spin_some();
                if (source!=mode) std::this_thread::sleep_for(1ms);
            }
            if (source!=mode) return false;
            required_source=mode;
        }
        return true;
    }
    void send(const State& cmd) override {
        if(!service) throw std::logic_error("observer cannot send");
        Arm a,b;
        Body trunk;
        Head neck;
        const auto stamp=node->now();
        a.header.stamp=b.header.stamp=trunk.header.stamp=neck.header.stamp=stamp;
        for(int i=0;i<7;i++) {
            a.positions[i]=cmd.q[i+3];
            b.positions[i]=cmd.q[i+10];
        }
        trunk.positions={cmd.q[0],cmd.q[1],cmd.q[2],0.,0.,0.};
        neck.positions={cmd.head[0],cmd.head[1],0.};
        left->publish(a);
        right->publish(b);
        body->publish(trunk);
        head->publish(neck);
    }
};
}
std::unique_ptr<Transport> make_ros_transport(bool observe_only,bool guarded) {
    rclcpp::init(0,nullptr,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
    return std::make_unique<RosTransport>(observe_only,guarded);
}
}
