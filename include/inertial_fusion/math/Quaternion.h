#ifndef QUATERNION_H
#define QUATERNION_H
#include <Eigen/Geometry>

namespace inertial_fusion::math
{

// 单位四元数合法性检查
bool isUnitQuaternion(
    const Eigen::Quaterniond& q,
    double tolerance = 1e-12
);

// 轴角转换为四元数
Eigen::Quaterniond axisAngleToQuaternion(
    const Eigen::Vector3d& axis,
    double angleRad
);

// 四元数转换为旋转矩阵
Eigen::Matrix3d quaternionToRotationMatrix(
    const Eigen::Quaterniond& q
);

// 旋转矩阵转换为四元数
Eigen::Quaterniond rotationMatrixToQuaternion(
    const Eigen::Matrix3d& R
);

// 用四元数来旋转一个向量
Eigen::Vector3d rotateVector(
    const Eigen::Quaterniond& q,
    const Eigen::Vector3d& v
);

// 判断两个四元数是否表示相同旋转
bool isSameRotation(
    const Eigen::Quaterniond& q1,
    const Eigen::Quaterniond& q2,
    double tolerance = 1e-12
);

}
#endif
