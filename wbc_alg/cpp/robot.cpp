#include "robot.hpp"
#include <algorithm>
#include <stdexcept>

namespace wbc {
Robot::Robot(const std::string& dir) {
    if (mj_version()!=mjVERSION_HEADER) throw std::runtime_error("MuJoCo header/runtime mismatch");
    char err[1024]{};
    model.reset(mj_loadXML((dir+"/Gento_Skye_wbc.urdf").c_str(),nullptr,err,sizeof(err)));
    if (!model) throw std::runtime_error(std::string("load URDF: ")+err);
    data.reset(mj_makeData(model.get()));
    if (!data) throw std::runtime_error("mj_makeData failed");
    auto lookup = [&](mjtObj kind, const std::string& name) {
        int id = mj_name2id(model.get(),kind,name.c_str());
        if (id<0) throw std::runtime_error("missing "+name);
        return id;
    };
    for (int i=0; i<17; ++i) {
        std::string name = i<3 ? "waist_joint_"+std::to_string(i+1) :
            "Joint"+std::to_string(1+(i-3)%7)+(i<10 ? "_L":"_R");
        int id = lookup(mjOBJ_JOINT,name);
        if (model->jnt_type[id] != (i==0 ? mjJNT_SLIDE : mjJNT_HINGE))
            throw std::runtime_error("unexpected joint type "+name);
        pos[i]=model->jnt_qposadr[id];
        dof[i]=model->jnt_dofadr[id];
    }
    bodies[0]=lookup(mjOBJ_BODY,"TCP_Link_L");
    bodies[1]=lookup(mjOBJ_BODY,"TCP_Link_R");
    scratch.resize(6,model->nv);
}
void Robot::kinematics(const Vec& q, Poses& poses, Jacobian& J) {
    if (!q.allFinite()) throw std::runtime_error("non-finite joints");
    for (int i=0; i<17; ++i) data->qpos[pos[i]]=q[i];
    mj_kinematics(model.get(),data.get());
    mj_comPos(model.get(),data.get());
    for (int i=0; i<2; ++i) {
        const int b=bodies[i];
        poses[i].setIdentity();
        poses[i].topLeftCorner<3,3>()=Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(data->xmat+9*b);
        poses[i].topRightCorner<3,1>()=Eigen::Map<const Eigen::Vector3d>(data->xpos+3*b);
        mj_jacBody(model.get(),data.get(),scratch.data(),scratch.data()+3*model->nv,b);
        for (int j=0; j<17; ++j) J.block<6,1>(6*i,j)=scratch.col(dof[j]);
    }
}
Error pose_error(const Poses& cur, const Poses& target) {
    Error e;
    for(int i=0;i<2;++i) {
        e.segment<3>(6*i)=target[i].topRightCorner<3,1>()-cur[i].topRightCorner<3,1>();
        Eigen::AngleAxisd a(target[i].topLeftCorner<3,3>()*cur[i].topLeftCorner<3,3>().transpose());
        e.segment<3>(6*i+3)=a.angle()*a.axis();
    }
    return e;
}
Eigen::Matrix3d rot(const Eigen::Vector3d& v) {
    const double theta=v.norm();
    if(theta==0.) return Eigen::Matrix3d::Identity();
    return Eigen::AngleAxisd(theta,v/theta).toRotationMatrix();
}
Poses blend(const Poses& a, const Poses& b, double u) {
    u=std::clamp(u,0.,1.);
    auto e=pose_error(a,b);
    Poses out=a;
    for (int i=0;i<2;++i) {
        out[i].topRightCorner<3,1>()=(1-u)*a[i].topRightCorner<3,1>()+u*b[i].topRightCorner<3,1>();
        out[i].topLeftCorner<3,3>()=rot(u*e.segment<3>(6*i+3))*a[i].topLeftCorner<3,3>();
    }
    return out;
}
std::pair<double,double> distance(const Poses& a,const Poses& b) {
    auto e=pose_error(a,b);
    return {std::max(e.segment<3>(0).norm(),e.segment<3>(6).norm()),
            std::max(e.segment<3>(3).norm(),e.segment<3>(9).norm())};
}
}
