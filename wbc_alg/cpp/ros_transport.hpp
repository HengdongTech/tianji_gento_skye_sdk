#pragma once
#include "loop.hpp"
namespace wbc {
std::unique_ptr<Transport> make_ros_transport(bool observe_only, bool guarded=false);
}
