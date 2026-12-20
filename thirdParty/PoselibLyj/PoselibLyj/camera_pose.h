#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace poseliblyj {

struct alignas(32) CameraPose {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Eigen::Vector4d q;
    Eigen::Vector3d t;

    CameraPose() : q(1.0, 0.0, 0.0, 0.0), t(Eigen::Vector3d::Zero()) {}
    CameraPose(const Eigen::Vector4d& rotation, const Eigen::Vector3d& translation)
        : q(rotation), t(translation) {}
    CameraPose(const Eigen::Matrix3d& rotation, const Eigen::Vector3d& translation)
        : t(translation) {
        const Eigen::Quaterniond quaternion(rotation);
        q << quaternion.w(), quaternion.x(), quaternion.y(), quaternion.z();
    }

    Eigen::Matrix3d R() const {
        Eigen::Quaterniond quaternion(q(0), q(1), q(2), q(3));
        if (quaternion.squaredNorm() == 0.0) {
            return Eigen::Matrix3d::Identity();
        }
        return quaternion.normalized().toRotationMatrix();
    }

    Eigen::Matrix<double, 3, 4> Rt() const {
        Eigen::Matrix<double, 3, 4> result;
        result.block<3, 3>(0, 0) = R();
        result.col(3) = t;
        return result;
    }
};

} // namespace poseliblyj
