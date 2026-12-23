#include "inertial_fusion/imu/InitialAttitude.h"
#include "inertial_fusion/math/Quaternion.h"
#include "inertial_fusion/math/Rotation.h"
#include <stdexcept>
#include <cmath>
namespace inertial_fusion::imu
{
using namespace inertial_fusion::math;
// 估计初始姿态函数
[[nodiscard]] Eigen::Quaterniond estimateInitialAttitude(
    const Eigen::Vector3d& meanSpecificForce,
    double heading_rad
)
{
    // 输入平均比力非法，抛出异常
    if(!(
        meanSpecificForce.allFinite() &&
        meanSpecificForce.norm() > 1e-6
    ))
        throw std::invalid_argument("Invalid mean specific force");

    // 输入航向角非法，抛出异常
    if(!std::isfinite(heading_rad))
        throw std::invalid_argument("Invalid heading");

    // 利用平均比力计算俯仰角和横滚角
    const double f_x = meanSpecificForce[0];
    const double f_y = meanSpecificForce[1];
    const double f_z = meanSpecificForce[2];

    // 比力方向接近车体Y轴（车前），抛出异常
    if(
        std::hypot(f_x, f_z) / meanSpecificForce.norm() < 1e-6
    )
        throw std::invalid_argument("Abnormal specific force direction.");

    const double roll_rad = std::atan2(-f_x, f_z);
    const double pitch_rad = std::atan2(f_y, std::hypot(f_x, f_z));

    // 俯仰角和横滚角，航向角构造旋转矩阵
    const Eigen::Matrix3d rotationMatrix = rotationZ(-heading_rad) * rotationX(pitch_rad) * rotationY(roll_rad);

    // 旋转矩阵转换为单位四元数，即为初始姿态四元数
    const Eigen::Quaterniond qbn = rotationMatrixToQuaternion(rotationMatrix);

    return qbn;
}








}
