// Offline differential testing. Feed identical, prefiltered targets to the two solvers.
#include "solver.hpp"
#include "robot.hpp"
#include "collision.hpp"

#include <chrono>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
template<class Matrix>
void read(Matrix& m) {
    for (Eigen::Index i = 0; i < m.rows(); ++i)
        for (Eigen::Index j = 0; j < m.cols(); ++j)
            if (!(std::cin >> m(i,j))) throw std::runtime_error("Incomplete test fixture");
}
}

int main(int argc, char** argv) {
    using namespace wbc;
    try {
        const bool timing = argc == 3 && std::string(argv[2]) == "--timing";
        if (argc != 2 && !timing) throw std::runtime_error("Usage: solver_probe MODEL_DIR [--timing]");
        std::ios::sync_with_stdio(false);
        std::cin.tie(nullptr);
        int count, enabled;
        if (!(std::cin >> count >> enabled) || count <= 0 || (enabled != 0 && enabled != 1))
            throw std::runtime_error("Invalid fixture header");
        Robot robot(argv[1]);
        std::unique_ptr<Collision> collision;
        if (enabled) collision = std::make_unique<Collision>(argv[1]);
        Vec start;
        read(start);
        Solver solver(start, robot, collision.get());
        std::cout << std::setprecision(17);
        for (int tick = 0; tick < count; ++tick) {
            Poses target, prev;
            for (auto& p : target) read(p);
            for (auto& p : prev) read(p);
            using Clock = std::chrono::steady_clock;
            const auto begin = timing ? Clock::now() : Clock::time_point{};
            const Vec v = solver.step(target, prev);
            const auto end = timing ? Clock::now() : Clock::time_point{};
            for (int i = 0; i < 17; ++i) std::cout << solver.q[i] << ' ';
            for (int i = 0; i < 17; ++i) std::cout << v[i] << ' ';
            std::cout << solver.fail1 << ' ' << solver.fail2 << ' ' << solver.acc_relaxed << ' '
                      << solver.col_active << ' ' << solver.col_stop;
            if (timing) std::cout << ' ' << std::chrono::duration<double,std::milli>(end-begin).count();
            std::cout << '\n';
        }
    } catch (const std::exception& exc) {
        std::cerr << exc.what() << '\n';
        return 1;
    }
    return 0;
}
