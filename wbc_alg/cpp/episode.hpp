#pragma once
#include "robot.hpp"
#include <optional>
#include <vector>
namespace wbc {
struct State {
    Vec q;
    Eigen::Vector2d head;
    long long stamp_ns=-1;
};
struct Episode {
    std::vector<double> times;
    std::vector<Poses> targets;
    State initial;
    Episode(const std::string& file, Robot& robot);
    Poses at(double t) const;
};
}
