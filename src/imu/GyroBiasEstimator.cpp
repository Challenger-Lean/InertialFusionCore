#include "inertial_fusion/imu/GyroBiasEstimator.h"

namespace inertial_fusion::imu
{

// 放弃当前未完成的估计
void GyroBiasEstimator::discardUnfinished()
{
    // 清空角速度累加和
    sumAngularVelocity_ = Eigen::Vector3d::Zero();

    // 清空已接收的样本数量
    sampleCount_ = 0;

    // 重置估计起始时间
    estimatedStartTime_.reset();
}

// 重新初始化
void GyroBiasEstimator::reset()
{
    // 调用discardUnfinished()，重置数据
    discardUnfinished();

    // 清空上次有效输入时间
    previousValidTime_.reset();

    // 设置isEstimationCompleted_
    isEstimationCompleted_ = false;
}

// 逐帧接收 IMU 样本和静止检测结果，完成估计时输出零偏
[[nodiscard]] std::optional<Eigen::Vector3d> GyroBiasEstimator::update(
   const std::optional<StaticDetectionResult>& result,
    const ImuSample& sample
)
{
    // 已经完成估计，避免重复输出，等待主动重置
    if(isEstimationCompleted_)
    {
        return std::nullopt;
    }

    // 当前输入不合法，丢弃已经收集的数据，返回空值
    if(!(
        std::isfinite(sample.time) &&
        sample.time >= 0 &&
        sample.angularVelocity.allFinite()
    ))
    {
        discardUnfinished();
        return std::nullopt;
    }

    // 时间不连续，丢弃已经收集的数据，返回空值
    if(previousValidTime_ && sample.time <= *previousValidTime_)
    {
        discardUnfinished();
        return std::nullopt;
    }

    bool isInterruption = false;
    // 发生了中断，设置中断状态为真
    if(previousValidTime_ && sample.time - *previousValidTime_ > 0.05)
        isInterruption = true;

    // 更新上一次有效输入的时间
    previousValidTime_ = sample.time;

    // 中断状态为真，丢弃已经收集的数据，返回空值
    if(isInterruption)
    {
        discardUnfinished();
        return std::nullopt;
    }

    // 静止检测器检测为非静止，丢弃已经收集的数据，返回空值
    if(result.has_value() && !(*result).isStaticCandidate)
    {
        discardUnfinished();
        return std::nullopt;
    }

    // 静止检测器检测为静止候选，开始收集数据
    // 检查估计开始时间是否有值，如果没有，设置值
    if(result.has_value() && (*result).isStaticCandidate)
    {
        if(!estimatedStartTime_)
            estimatedStartTime_ = (*result).time;
    }

    // 静止检测器返回空值
    // 检查是否开始估计，如果没有，返回空值
    if(!estimatedStartTime_)
        return std::nullopt;

    // 存在检测结果，且检测结果时间已经超过计划估计结束时刻，
    // 调用 discardUnfinished() 并返回空值
    if(
        result.has_value() &&
        (*result).time > *estimatedStartTime_ + estimatedDuration_
    )
    {
        discardUnfinished();
        return std::nullopt;
    }

    // 估计时长已经足够
    if(sample.time - *estimatedStartTime_ >= estimatedDuration_)
    {
        // 不满足输出条件，返回空值
        if(!(
            result.has_value() &&
            (*result).isStaticCandidate &&
            *estimatedStartTime_ + estimatedDuration_ == (*result).time &&
            sampleCount_ > 0
        ))
            return std::nullopt;

        // 满足输出条件, 计算并保存零偏, 更新完成状态， 返回估计结果
        Eigen::Vector3d estimatedGyroBias = sumAngularVelocity_ / static_cast<double>(sampleCount_);

        isEstimationCompleted_ = true;

        return estimatedGyroBias;
    }
    // 估计时长还不够，累加数据和样本量
    sumAngularVelocity_ += sample.angularVelocity;
    ++sampleCount_;

    return std::nullopt;
}




}
