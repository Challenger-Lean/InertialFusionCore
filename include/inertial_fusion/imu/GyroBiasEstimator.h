#ifndef GYRO_BIAS_ESTIMATOR_H
#define GYRO_BIAS_ESTIMATOR_H

#include "inertial_fusion/types/ImuSample.h"
#include "inertial_fusion/imu/StaticDetector.h"
#include <optional>
#include <Eigen/Core>
#include <cstddef>
#include <stdexcept>

namespace inertial_fusion::imu
{
class GyroBiasEstimator
{
public:
    // 逐帧接收 IMU 样本和静止检测结果，完成估计时输出零偏
    [[nodiscard]] std::optional<Eigen::Vector3d> update(
        const std::optional<StaticDetectionResult>& result,
        const ImuSample& sample
    );

    // 重新初始化
    void reset();

    // 构造函数
    explicit GyroBiasEstimator(int estimatedDuration = 5)
        : estimatedDuration_ {estimatedDuration}
    {
        if(estimatedDuration <= 0)
            throw std::invalid_argument("Invalid estimatedDuration");
    }
private:
    // 配置估计时长
    int estimatedDuration_ {};

    // 角速度累加和
    Eigen::Vector3d sumAngularVelocity_ = Eigen::Vector3d::Zero();

    // 样本数量
    std::size_t sampleCount_ {};

    // 估计起始时刻
    std::optional<double> estimatedStartTime_;

    // 上一有效输入时刻
    std::optional<double> previousValidTime_;

    // 是否完成估计
    bool isEstimationCompleted_ {};

    // 放弃当前未完成的估计
    void discardUnfinished();

};
}

#endif
