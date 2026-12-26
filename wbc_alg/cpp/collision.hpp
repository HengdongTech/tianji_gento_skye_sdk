#pragma once

#include "types.hpp"

#include <memory>
#include <string>
#include <vector>

namespace wbc {

struct Query {
    std::vector<int> ids;
    V distances;
    Mat gradients;
};

// One instance per control loop. The data and brake buffers are reused.
class Collision {
public:
    explicit Collision(const std::string& model_dir);
    ~Collision();

    Query query(const Vec& q, double distmax);
    bool hand(int id) const;
    bool stop_safe(const Vec& q, const Vec& qd, const Limits& limits, const Query& current);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace wbc
