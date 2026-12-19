#ifndef IMU_MODEL_H
#define IMU_MODEL_H
#include "inertial_fusion/types/ImuSample.h"
#include "inertial_fusion/types/ImuBias.h"
#include <Eigen/Geometry>
namespace inertial_fusion::imu
{
// IMU 零偏补偿
[[nodiscard]] ImuSample compensateImuBias(
    const ImuSample& sample,
    const ImuBias& bias
);

// 恢复导航系运动加速度
[[nodiscard]] Eigen::Vector3d computeNavigationAcceleration(
    const Eigen::Quaterniond& qbn,
    const Eigen::Vector3d& correctedSpecificForce
);

}

#endif
