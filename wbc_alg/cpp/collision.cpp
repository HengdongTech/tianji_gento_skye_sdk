#include "collision.hpp"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <set>
#include <stdexcept>
#include <utility>

namespace wbc {
namespace {
constexpr int n_pairs = 261;
constexpr int n_joints = 17;
constexpr int n_wrist = 8;
constexpr double d_stop = 0.010;
constexpr double d_stop_hand = 0.003;
constexpr double look = 0.05;
constexpr double max_distance = std::max(d_stop, d_stop_hand) + look;
using Margins = std::array<double, n_pairs>;
using XYZ = Eigen::Map<const Eigen::Vector3d>;

struct Pair {
    int a, b;
    double radius;
    bool hand;
};

int id_for(const mjModel* model, mjtObj type, const std::string& name) {
    const int id = mj_name2id(model, type, name.c_str());
    if (id < 0) throw std::runtime_error("Missing collision object " + name);
    return id;
}

bool hand_geom(const std::string& name) {
    if (name.empty() || (name[0] != 'L' && name[0] != 'R')) return false;
    auto part = name.substr(1);
    return part == "6" || part == "7" || part == "mount" || part == "grip" || part == "finger";
}

}  // namespace

struct Collision::Impl {
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data{nullptr, mj_deleteData};
    std::array<int, n_joints> joints{};
    std::array<Pair, n_pairs> pairs{};
    std::vector<std::vector<int>> ancestors;
    std::vector<Vec> path, travel;
    Margins threshold{}, first{}, second{}, distances{};
    std::array<Vec, n_pairs> gradient;
    std::array<int, n_pairs> ids{};

    explicit Impl(const std::string& dir) {
        std::ifstream manifest(dir + "/collision_pairs.txt");
        std::string tag;
        int version, count;
        if (!(manifest >> tag >> version >> count) || tag != "skye-pairs-v1" ||
            count != n_pairs || version != mj_version() || mj_version() != mjVERSION_HEADER)
            throw std::runtime_error("Missing/incompatible collision assets. Run export_collision.py locally");
        model.reset(mj_loadModel((dir + "/collision.mjb").c_str(), nullptr));
        if (!model) throw std::runtime_error("Cannot load collision.mjb");
        const auto* m = model.get();
        data.reset(mj_makeData(m));
        if (!data) throw std::runtime_error("Cannot allocate collision mjData");
        for (int i = 0; i < n_joints; ++i) {
            const std::string name = i < 3 ? "waist_joint_" + std::to_string(i + 1)
                : "Joint" + std::to_string((i - 3) % 7 + 1) + (i < 10 ? "_L" : "_R");
            joints[i] = id_for(m, mjOBJ_JOINT, name);
            if (m->jnt_type[joints[i]] != (i == 0 ? mjJNT_SLIDE : mjJNT_HINGE))
                throw std::runtime_error("Unexpected collision joint type for " + name);
        }
        ancestors.resize(m->nbody);
        for (int body = 1; body < m->nbody; ++body)
            for (int b = body; b > 0; b = m->body_parentid[b])
                for (int i = 0; i < n_joints; ++i)
                    if (m->jnt_bodyid[joints[i]] == b) ancestors[body].push_back(i);
        std::set<std::pair<int,int>> seen;
        int hands = 0;
        std::string a, b;
        for (auto& pair : pairs) {
            int h;
            if (!(manifest >> a >> b >> h) || h != int(hand_geom(a) && hand_geom(b)))
                throw std::runtime_error("Invalid collision pair or clearance class");
            pair.a = id_for(m, mjOBJ_GEOM, a);
            pair.b = id_for(m, mjOBJ_GEOM, b);
            if (pair.a == pair.b || !seen.insert(std::minmax(pair.a, pair.b)).second)
                throw std::runtime_error("Duplicate or reflexive collision pair");
            pair.hand = h;
            hands += h;
            pair.radius = m->geom_rbound[pair.a] + m->geom_rbound[pair.b];
            if (!(pair.radius > 0) || !std::isfinite(pair.radius))
                throw std::runtime_error("Bad collision bounding radius");
        }
        if (hands != 25 || (manifest >> tag))
            throw std::runtime_error("Unexpected collision pair list");
        // Maximum nominal arm braking horizon is 144/(0.9*450*dt) = 71.1 ticks.
        path.reserve(80);
        travel.reserve(80);
    }

    void pose(const Vec& q) {
        for (int i = 0; i < n_joints; ++i) data->qpos[model->jnt_qposadr[joints[i]]] = q[i];
        mj_kinematics(model.get(), data.get());
    }

    double center_squared(const Pair& pair) const {
        const auto* x = data->geom_xpos;
        return (XYZ(x + 3*pair.a) - XYZ(x + 3*pair.b)).squaredNorm();
    }

    // d(distance)/dq = n . (v_B - v_A). Slide joints translate along
    // their axis, hinge joints rotate the closest point about their anchor.
    void accumulate(Vec& g, int geom, const Eigen::Vector3d& point,
                    const Eigen::Vector3d& normal, double sign) const {
        for (int i : ancestors[model->geom_bodyid[geom]]) {
            const int j = joints[i];
            const XYZ axis(data->xaxis + 3*j);
            if (model->jnt_type[j] == mjJNT_SLIDE) {
                g[i] += sign * axis.dot(normal);
            } else {
                const XYZ anchor(data->xanchor + 3*j);
                g[i] += sign * axis.dot((point-anchor).cross(normal));
            }
        }
    }

    double margin(int i) const {
        const auto& pair = pairs[i];
        // Keep the Python distances() broad-phase boundary and capped distance.
        if (std::sqrt(center_squared(pair)) - pair.radius >= max_distance)
            return max_distance - threshold[i];
        return mj_geomDistance(model.get(), data.get(), pair.a, pair.b, max_distance, nullptr)
               - threshold[i];
    }

    bool endpoint(const Vec& q, Margins& out) {
        pose(q);
        for (int i = 0; i < n_pairs; ++i) {
            out[i] = margin(i);
            if (!(out[i] >= -1e-12)) return false;
        }
        return true;
    }

    bool check_path() {
        Margins* left = &first;
        Margins* right = &second;
        if (!endpoint(path.front(), *left)) return false;
        std::array<int, n_pairs> close{};
        for (std::size_t a = 0; a + 1 < path.size();) {
            // Braking motion is monotone in each joint. Pick the farthest
            // endpoint within 7 mm / 2 degrees, at least one tick ahead.
            std::size_t b = a + 1;
            while (b + 1 < path.size()) {
                const Vec delta = travel[b+1] - travel[a];
                if (delta[0] > .007 || delta.tail<16>().maxCoeff() > 2*rad) break;
                ++b;
            }
            if (!endpoint(path[b], *right)) return false;
            if (b > a + 1) {
                int n = 0;
                for (int i = 0; i < n_pairs; ++i)
                    if (std::min((*left)[i], (*right)[i]) < look) close[n++] = i;
                for (auto k = a + 1; n && k < b; ++k) {
                    pose(path[k]);
                    for (int j = 0; j < n; ++j)
                        if (!(margin(close[j]) >= -1e-12)) return false;
                }
            }
            std::swap(left, right);
            a = b;
        }
        return true;
    }
};

Collision::Collision(const std::string& dir) : impl_(std::make_unique<Impl>(dir)) {}
Collision::~Collision() = default;
bool Collision::hand(int id) const { return impl_->pairs.at(id).hand; }

Query Collision::query(const Vec& q, double distmax) {
    if (!q.allFinite() || !(distmax > 0) || !std::isfinite(distmax))
        throw std::invalid_argument("Invalid self-collision query");
    auto& c = *impl_;
    c.pose(q);
    int n = 0;
    for (int i = 0; i < n_pairs; ++i) {
        const auto& pair = c.pairs[i];
        const double reach = distmax + pair.radius;
        if (c.center_squared(pair) >= reach * reach) continue;
        double points[6]{};
        const double d = mj_geomDistance(c.model.get(), c.data.get(), pair.a, pair.b, distmax, points);
        if (!std::isfinite(d)) throw std::runtime_error("Non-finite collision distance");
        if (d >= distmax) continue;
        c.ids[n] = i;
        c.distances[n] = d;
        auto& g = c.gradient[n];
        g.setZero();
        const XYZ a(points), b(points+3);
        const Eigen::Vector3d diff = b-a;
        const double norm = diff.norm();
        if (!std::isfinite(norm)) throw std::runtime_error("Non-finite closest points");
        if (norm > 1e-9) {
            const Eigen::Vector3d normal = (d < 0 ? -1. : 1.) * diff / norm;
            c.accumulate(g, pair.a, a, normal, -1.);
            c.accumulate(g, pair.b, b, normal, 1.);
        }
        ++n;
    }
    Query out;
    out.ids.assign(c.ids.begin(), c.ids.begin() + n);
    out.distances = Eigen::Map<const V>(c.distances.data(), n);
    out.gradients.resize(n, n_joints);
    for (int i = 0; i < n; ++i) out.gradients.row(i) = c.gradient[i].transpose();
    return out;
}

bool Collision::stop_safe(const Vec& q, const Vec& qd, const Limits& l, const Query& current) {
    if (!q.allFinite() || !qd.allFinite() || !l.acc.allFinite() || l.acc.minCoeff() <= 0 ||
        !(l.brake_scale > 0) || !std::isfinite(l.brake_scale) ||
        l.C.rows() != n_wrist || l.C.cols() != n_joints ||
        current.distances.size() != static_cast<Eigen::Index>(current.ids.size()) ||
        !current.distances.allFinite()) return false;

    auto& c = *impl_;
    for (int i = 0; i < n_pairs; ++i)
        c.threshold[i] = c.pairs[i].hand ? d_stop_hand : d_stop;
    for (std::size_t j = 0; j < current.ids.size(); ++j) {
        auto& d = c.threshold.at(current.ids[j]);
        d = std::min(d, current.distances[j]);
    }

    const Vec step = l.brake_scale * l.acc * dt;
    const Vec velocity = qd.cwiseAbs();
    const Vec count = (velocity.array() / step.array()).floor();
    // A valid 200 Hz profile fits the reserved horizon. On invalid inputs
    // fail closed rather than allocating an unbounded path in the loop.
    if (!count.allFinite() || count.maxCoeff() >= 80) return false;
    const Vec q1 = q + dt * qd;
    const Vec lower = l.lo.cwiseMin(q).array() - 1e-9;
    const Vec upper = l.hi.cwiseMax(q).array() + 1e-9;
    const Eigen::Matrix<double,n_wrist,1> wrist = (l.C*q).array().max(l.wrist_limit) + 1e-9;
    // Check every joint and every coupled wrist row for every tick, including
    // q1. Different joints can stop at different instants.
    c.path.clear();
    c.travel.clear();
    const int last = static_cast<int>(count.maxCoeff());
    for (int i = 0; i <= last; ++i) {
        const auto k = count.array().min(double(i));
        const Vec moved = dt * (k*velocity.array() - k*(k+1.)*.5*step.array());
        const Vec x = q1.array() + qd.array().sign()*moved.array();
        if (!x.allFinite() || (x.array() < lower.array()).any() ||
            (x.array() > upper.array()).any() || ((l.C*x).array() > wrist.array()).any())
            return false;
        c.path.push_back(x);
        c.travel.push_back(moved);
    }
    return c.check_path();
}

}  // namespace wbc
