#include "episode.hpp"
#include <H5Cpp.h>
#include <algorithm>
#include <stdexcept>
#include <cstdint>

namespace wbc {
Episode::Episode(const std::string& file, Robot& robot) {
    H5::Exception::dontPrint();
    try {
        H5::H5File input(file,H5F_ACC_RDONLY);
        const char *path="action", *clock="timestamps/action_ns";
        if (H5Lexists(input.getId(),"states/values",H5P_DEFAULT)>0) {
            path="states/values"; clock="states/timestamp_ns";
        } else if (H5Lexists(input.getId(),"actions/values",H5P_DEFAULT)>0) {
            path="actions/values"; clock="actions/timestamp_ns";
        }
        const auto values=input.openDataSet(path);
        const auto stamps=input.openDataSet(clock);
        auto space=values.getSpace(), ts=stamps.getSpace();
        hsize_t dims[2], n;
        if (space.getSimpleExtentNdims()!=2 || ts.getSimpleExtentNdims()!=1)
            throw std::runtime_error("expected [N,21] and [N] episode datasets");
        space.getSimpleExtentDims(dims);
        ts.getSimpleExtentDims(&n);
        if (n<2 || n!=dims[0] || dims[1]!=21 || n>10000000)
            throw std::runtime_error("invalid episode dimensions");
        std::vector<int64_t> t(n);
        std::vector<double> x(n*21);
        stamps.read(t.data(),H5::PredType::NATIVE_INT64);
        values.read(x.data(),H5::PredType::NATIVE_DOUBLE);
        times.resize(n);
        targets.resize(n);
        for (size_t i=0;i<n;++i) {
            const Eigen::Map<const Eigen::VectorXd> row(x.data()+21*i,21);
            if (!row.allFinite() || (i && t[i]<=t[i-1])) throw std::runtime_error("invalid episode states/timestamps");
            times[i]=static_cast<double>(uint64_t(t[i])-uint64_t(t.front()))*1e-9;
            if (i && times[i]<=times[i-1]) throw std::runtime_error("timestamps not distinct");
            Vec q;
            q << row[16],row[18],row[17],row.head<7>(),row.segment<7>(8);
            if (i==0) initial=State{q,row.tail<2>()};
            Jacobian j;
            robot.kinematics(q,targets[i],j);
        }
    } catch(const H5::Exception& ex) {
        throw std::runtime_error("episode "+file+": "+ex.getDetailMsg());
    }
}
Poses Episode::at(double t) const {
    t=std::clamp(t,0.,times.back());
    size_t i=std::min<size_t>(std::upper_bound(times.begin(),times.end(),t)-times.begin()-1,times.size()-2);
    return blend(targets[i],targets[i+1],(t-times[i])/(times[i+1]-times[i]));
}
}
