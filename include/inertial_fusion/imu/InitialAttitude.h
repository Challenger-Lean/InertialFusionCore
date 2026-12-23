#ifndef INITIAL_ATTITUDE_H
#define INITIAL_ATTITUDE_H
#include <Eigen/Geometry>
namespace inertial_fusion::imu
{

// 估计初始姿态函数
[[nodiscard]] Eigen::Quaterniond estimateInitialAttitude(
    const Eigen::Vector3d& meanSpecificForce,
    double heading_rad
);


}




#endif
