#ifndef SO3_H
#define SO3_H
#include <Eigen/Geometry>

namespace inertial_fusion::math
{
// 向量转换为反对称矩阵
    Eigen::Matrix3d skew(const Eigen::Vector3d& v);

// 旋转向量转换为旋转矩阵
    Eigen::Matrix3d expSO3(const Eigen::Vector3d& rotationVector);

// 旋转向量转换为四元数
    Eigen::Quaterniond rotationVectorToQuaternion(
        const Eigen::Vector3d& rotationVector
    );

}
#endif
