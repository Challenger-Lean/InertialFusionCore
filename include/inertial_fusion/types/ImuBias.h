#ifndef IMU_BIAS_H
#define IMU_BIAS_H
#include <Eigen/Core>
namespace inertial_fusion
{

// IMU 零偏数据结构
struct ImuBias
{
    // 陀螺仪零偏
    Eigen::Vector3d gyroBias = Eigen::Vector3d::Zero();

    // 加速度计零偏
    Eigen::Vector3d accelBias = Eigen::Vector3d::Zero();


};

}

#endif
