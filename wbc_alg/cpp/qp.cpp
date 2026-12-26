#include "qp.hpp"
#include <api.h>
#include <stdexcept>
#include <vector>

namespace wbc {
bool qp(const Mat& H, const V& f, const Mat& A, const V& upper, const V& lower, V& x) {
    const int n = f.size(), m = upper.size(), ms = m-A.rows();
    if (n == 0 || H.rows()!=n || H.cols()!=n || A.cols()!=n || lower.size()!=m ||
        (ms!=0 && ms!=n) || !H.allFinite() || !f.allFinite() || !A.allFinite() ||
        !upper.allFinite() || lower.hasNaN())
        throw std::runtime_error("invalid QP data");
    using RowMatrix = Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
    const RowMatrix h = H, a = A;
    std::vector<int> sense(m,0);
    V lam(m);
    x.resize(n);
    DAQPProblem problem{n,m,ms,h.data(),f.data(),a.data(),upper.data(),lower.data(),
                        sense.data(),nullptr,0,0};
    DAQPSettings settings{};
    daqp_default_settings(&settings);
    settings.primal_tol = settings.dual_tol = 1e-9;
    DAQPResult result{};
    result.x = x.data();
    result.lam = lam.data();
    daqp_quadprog(&result,&problem,&settings);
    return result.exitflag==1 && x.allFinite();
}
}
