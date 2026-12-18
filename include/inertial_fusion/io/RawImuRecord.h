#ifndef RAW_IMU_RECORD_H
#define RAW_IMU_RECORD_H
#include <Eigen/Core>
namespace inertial_fusion::io
{
// 存放IMU原始数据
struct RawImuRecord
{
    // GNSS周内秒
    double time {};

    // FRD坐标系角增量
    Eigen::Vector3d deltaAngleFrd = Eigen::Vector3d::Zero();

    // FRD坐标系速度增量
    Eigen::Vector3d deltaVelocityFrd = Eigen::Vector3d::Zero();

};
}
#endif
