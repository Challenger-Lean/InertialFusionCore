#include "inertial_fusion/types/ImuSample.h"
#include "inertial_fusion/types/ImuBias.h"
#include "inertial_fusion/imu/ImuModel.h"
#include "inertial_fusion/math/Quaternion.h"
#include <Eigen/Geometry>
#include <stdexcept>
#include <cmath>
namespace inertial_fusion::imu
{
using namespace inertial_fusion::math;

// IMU 零偏补偿
[[nodiscard]] ImuSample compensateImuBias(
    const ImuSample& sample,
    const ImuBias& bias
)
{
    // 检查输入
        // 非法时间
        if(!std::isfinite(sample.time))
            throw std::invalid_argument("Time is invalid");

        // 非法时间差
        if(!(std::isfinite(sample.dt) && sample.dt > 0))
            throw std::invalid_argument("Time difference is invalid");

        // 非法角速度
        if(!sample.angularVelocity.allFinite())
            throw std::invalid_argument("AngularVelocity is invalid");

        // 非法比力
        if(!sample.specificForce.allFinite())
            throw std::invalid_argument("SpecificForce is invalid");

        // 非法零偏
        if(!(bias.gyroBias.allFinite() && bias.accelBias.allFinite()))
            throw std::invalid_argument("Bias is invalid");

    // 初始化返回对象
    ImuSample compensatedSample = sample;

    // 角速度补偿
    compensatedSample.angularVelocity -= bias.gyroBias;

    // 比力补偿
    compensatedSample.specificForce -= bias.accelBias;

    return compensatedSample;
}

// 恢复导航系运动加速度
[[nodiscard]] Eigen::Vector3d computeNavigationAcceleration(
    const Eigen::Quaterniond& qbn,
    const Eigen::Vector3d& correctedSpecificForce
)
{
    // 检查输入
        // 不是单位四元数
        if(!isUnitQuaternion(qbn))
            throw std::invalid_argument("Quaternion is not a unit quaternion");

        // 补偿后的比力非法
        if(!correctedSpecificForce.allFinite())
            throw std::invalid_argument("Specific Force is invalid");

    // 旋转比力坐标系从机体系到导航系, 同时恢复运动加速度
    return rotateVector(qbn, correctedSpecificForce) + Eigen::Vector3d{0, 0, -9.81};
}

}
