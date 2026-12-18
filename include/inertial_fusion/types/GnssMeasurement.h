#ifndef GNSS_MEASUREMENT_H
#define GNSS_MEASUREMENT_H
#include <Eigen/Core>

namespace inertial_fusion
{

// GNSS 内部标准数据结构
struct GnssMeasurement
{
    // GNSS 周内秒
    double time {};

    // 大地纬度
    double latitude {};

    // 大地经度
    double longitude {};

    // 大地高
    double height {};

    // ENU 坐标系下位置标准差
    Eigen::Vector3d positionStdEnu = Eigen::Vector3d::Zero();

};

}
#endif
