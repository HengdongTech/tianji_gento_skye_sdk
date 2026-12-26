// Offline differential test adapter. Reads numeric fixtures from stdin.
// No ROS, command transport, file writes or control loop.
#include "collision.hpp"

#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace {
template<class Matrix>
void read(Matrix& m) {
    for (Eigen::Index i = 0; i < m.rows(); ++i)
        for (Eigen::Index j = 0; j < m.cols(); ++j)
            if (!(std::cin >> m(i,j))) throw std::runtime_error("Incomplete test fixture");
}
}  // namespace

int main(int argc, char** argv) {
    using namespace wbc;
    try {
        if (argc != 2) throw std::runtime_error("Usage: collision_probe MODEL_DIR");
        Collision collision(argv[1]);
        Limits limits;
        limits.C.resize(8,17);
        read(limits.lo);
        read(limits.hi);
        read(limits.speed);
        read(limits.acc);
        read(limits.C);
        if (!(std::cin >> limits.wrist_limit >> limits.brake_scale))
            throw std::runtime_error("Missing wrist or braking parameters");
        Vec q, qd;
        double radius;
        std::cout << std::setprecision(17);
        while (std::cin >> radius) {
            read(q);
            read(qd);
            const auto current = collision.query(q, radius);
            std::cout << current.ids.size() << ' '
                      << collision.stop_safe(q, qd, limits, current) << '\n';
            for (std::size_t i = 0; i < current.ids.size(); ++i) {
                int id = current.ids[i];
                std::cout << id << ' ' << collision.hand(id) << ' ' << current.distances[i];
                for (int k = 0; k < 17; ++k) std::cout << ' ' << current.gradients(i,k);
                std::cout << '\n';
            }
        }
        if (!std::cin.eof()) throw std::runtime_error("Bad test input");
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
    return 0;
}
