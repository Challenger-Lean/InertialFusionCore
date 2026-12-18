#include "inertial_fusion/io/ImuAdapter.h"
#include "inertial_fusion/math/Rotation.h"
#include <stdexcept>
#include <cmath>

namespace inertial_fusion::io
{
using namespace inertial_fusion::math;

// 对原始IMU数据进行单位和坐标系转换
[[nodiscard]] ImuSample adaptImuRecord(
    const RawImuRecord& current,
    double previousTime
)
{
    // 检查输入
        // 当前时间必须有限
        if(!std::isfinite(current.time))
            throw std::invalid_argument("Current time is invalid");
        // 上一时间必须有限
        if(!std::isfinite(previousTime))
            throw std::invalid_argument("Previous time is invalid");
        // 角增量必须有限
        if(!current.deltaAngleFrd.allFinite())
            throw std::invalid_argument("deltaAngle is invalid");
        // 速度增量必须有限
        if(!current.deltaVelocityFrd.allFinite())
            throw std::invalid_argument("deltaVelocity is invalid");

    // 计算采样间隔
    double deltaTime = current.time - previousTime;

    // 采样间隔必须有限且大于0
    if(!(std::isfinite(deltaTime) && deltaTime > 0))
        throw std::invalid_argument("Sampling interval is invalid");

    // 计算RFU坐标系下平均角速度
    Eigen::Vector3d averageAngularV_RFU = frdToRfu() * current.deltaAngleFrd / deltaTime;

    // 计算RFU坐标系下平均比力
    Eigen::Vector3d averageSpecificForce_RFU = frdToRfu() * current.deltaVelocityFrd / deltaTime;

    // 返回内部标准数据结构
    return ImuSample{
        current.time,
        deltaTime,
        averageAngularV_RFU,
        averageSpecificForce_RFU
    };
}







}
