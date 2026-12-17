#include "inertial_fusion/math/Quaternion.h"
#include "inertial_fusion/math/Rotation.h"
#include <cmath>
#include <stdexcept>
#include <algorithm>

namespace inertial_fusion::math
{
// 单位四元数合法性检查
bool isUnitQuaternion(
    const Eigen::Quaterniond& q,
    double tolerance
)
{
    // 输入检查
    if(!q.coeffs().allFinite())
        return false;
    if(!(std::isfinite(tolerance) && tolerance >= 0))
        return false;

    // 排除零四元数
    if(q == Eigen::Quaterniond{0,0,0,0})
        return false;

    // 模长必须为1
    if(std::abs(q.norm() - 1) > tolerance)
        return false;

    return true;
}

// 轴角转换为四元数
Eigen::Quaterniond axisAngleToQuaternion(
    const Eigen::Vector3d& axis,
    double angleRad
)
{
    // 输入检查
    if(!axis.allFinite())
        throw std::invalid_argument("Axis must be all finite");
    if(!std::isfinite(angleRad))
        throw std::invalid_argument("Angle(Rad) must be finite");
    if(axis == Eigen::Vector3d::Zero())
        throw std::invalid_argument("Vector(0,0,0) is invalid");

    // 转换为四元数的实部
    double w = std::cos(angleRad / 2);
    // 虚部向量
    Eigen::Vector3d v = axis / axis.blueNorm() * std::sin(angleRad / 2);

    // 返回四元数
    return Eigen::Quaterniond{w, v[0],v[1],v[2]};
}

// 四元数转换为旋转矩阵
Eigen::Matrix3d quaternionToRotationMatrix(
    const Eigen::Quaterniond& q
)
{
    // 检查输入是否为单位四元数
    if(!isUnitQuaternion(q))
        throw std::invalid_argument("Expect a unit quaternion");

    return q.toRotationMatrix();
}

// 旋转矩阵转换为四元数
Eigen::Quaterniond rotationMatrixToQuaternion(
    const Eigen::Matrix3d& R
)
{
    // 检查输入是否为旋转矩阵
    if(!isRotationMatrix(R))
        throw std::invalid_argument("Expect a totation matrix");

    // 旋转角度接近180，Eigen会自动处理

    return Eigen::Quaterniond{R}.normalized();
}

// 用四元数来旋转一个向量
Eigen::Vector3d rotateVector(
    const Eigen::Quaterniond& q,
    const Eigen::Vector3d& v
)
{
    // 检查是否为单位四元数
    if(!isUnitQuaternion(q))
        throw std::invalid_argument("The input quaternion is invalid");

    // 检查输入的向量是否有限
    if(!v.allFinite())
        throw std::invalid_argument("The input vector is invalid");

    return q*v;
}

// 判断两个四元数是否表示相同旋转
bool isSameRotation(
    const Eigen::Quaterniond& q1,
    const Eigen::Quaterniond& q2,
    double tolerance
)
{
    // 检查两个输入四元数
    if(!(isUnitQuaternion(q1) && isUnitQuaternion(q2)))
        return false;

    // 检查容差
    if(!(std::isfinite(tolerance) && tolerance >= 0))
        return false;

    // 检查是否相同旋转
    if(std::min((q1.coeffs() - q2.coeffs()).blueNorm(), (q1.coeffs() + q2.coeffs()).blueNorm()) > tolerance)
        return false;

    return true;
}

}
