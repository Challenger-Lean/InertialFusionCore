#ifndef REFERENCE_STATE_H
#define REFERENCE_STATE_H
#include <Eigen/Geometry>
namespace inertial_fusion
{
// 参考状态的数据结构
struct ReferenceState
{
    // 原始GNSS周数
    int week {};

    // 周内秒
    double time {};

    // 大地纬度
    double latitude {};

    // 大地经度
    double longitude {};

    // 大地高
    double height {};

    // ENU 速度
    Eigen::Vector3d velocityEnu = Eigen::Vector3d::Zero();

    // RFU -> ENU 姿态转换的旋转四元数
    Eigen::Quaterniond qbn = Eigen::Quaterniond::Identity();

};


}
#endif
