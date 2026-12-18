#ifndef IMU_SAMPLE_H
#define IMU_SAMPLE_H
#include <Eigen/Core>
namespace inertial_fusion
{
// 内部标准数据结构(尚未进行零偏补偿)
struct ImuSample
{
    // 当前采样时刻
    double time {};

    // 采样间隔
    double dt {};

    // RFU坐标系平均角速度
    Eigen::Vector3d angularVelocity = Eigen::Vector3d::Zero();

    // RFU坐标系平均比力
    Eigen::Vector3d specificForce = Eigen::Vector3d::Zero();
};
}
#endif
