#include "inertial_fusion/imu/StaticDetector.h"
#include <stdexcept>
#include <cmath>
#include <Eigen/Core>
namespace inertial_fusion::imu
{

StaticDetector::StaticDetector(StaticDetectorConfig config)
    :config_ {config}
{
    // 输入检测
    if(!(
        std::isfinite(config.windowDuration)   &&
        std::isfinite(config.gyroThreshold)    &&
        std::isfinite(config.gravityThreshold) &&
        config.windowDuration > 0   &&
        config.gyroThreshold  > 0   &&
        config.gravityThreshold > 0 &&
        config.requiredWindows != 0
    ))
        throw std::invalid_argument("Input Config is invalid");

}

[[nodiscard]] std::optional<StaticDetectionResult> StaticDetector::update(
        const ImuSample& sample
    )
{
    // 检查IMU测量值与时间戳是否合法
    if(!(
        sample.angularVelocity.allFinite() &&
        sample.specificForce.allFinite() &&
        std::isfinite(sample.time) &&
        std::isfinite(sample.dt) &&
        sample.dt > 0
    ))
        return std::nullopt;

    // 不是首次接收数据，检查相邻时间戳是否严格递增
    if(previousTime_.has_value())
    {
        if(sample.time <= previousTime_)
            return std::nullopt;

        // 时间间隔超过0.05秒时视为采样中断
        if((sample.time - *previousTime_) > 0.05)
            reset();

    }

    // 首次接收数据，进行初始化
    if(!previousTime_.has_value())
    {
        previousTime_ = sample.time;
        nextDetectionTime_ = std::ceil(sample.time / config_.windowDuration) * config_.windowDuration + config_.windowDuration;
    }
    else
        previousTime_ = sample.time;

    // 判断是否达到检测时刻
    if(nextDetectionTime_ && sample.time >= *nextDetectionTime_)
    {
        // 提取本次检测窗口内的有效数据
        const auto result = evaluateWindow();

        // 更新检测时间
        *nextDetectionTime_ += config_.windowDuration;

        // 移除已经使用完的数据
        window_.clear();

        window_.push_back(sample);

        return result;
    }
    else
    {
        // 起始检测时间
        double startDetectionTime = *nextDetectionTime_ - config_.windowDuration;

        // 收集在检测窗口内的数据
        if(sample.time >= startDetectionTime)
            window_.push_back(sample);

        return std::nullopt;
    }

}

// 计算当前窗口特征并更新连续检测计数
[[nodiscard]] StaticDetectionResult StaticDetector::evaluateWindow()
{
    // 初始化三轴角速度和比力累加向量
    Eigen::Vector3d sumAngularVelocity = Eigen::Vector3d::Zero();
    Eigen::Vector3d sumSpecificForce = Eigen::Vector3d::Zero();

    // 遍历当前有效窗口数据
    for(const auto& sample : window_)
    {
        sumAngularVelocity += sample.angularVelocity;
        sumSpecificForce += sample.specificForce;
    }

    // 计算平均角速度与平均比力
    const Eigen::Vector3d meanAngularVelocity = sumAngularVelocity / window_.size();
    const Eigen::Vector3d meanSpecificForce = sumSpecificForce / window_.size();

    // 计算平均角速度模长
    const double meanAngularVelocityNorm = meanAngularVelocity.norm();

    // 计算平均比力的模长与重力加速度的差
    const double gravityError = std::abs(meanSpecificForce.norm() - 9.81);

    // 初始化标志
    bool windowPassed {};
    bool isStaticCandidate {};

    // 判断当前窗口是否满足两个检测条件
    if(
        meanAngularVelocityNorm < config_.gyroThreshold &&
        gravityError < config_.gravityThreshold
    )
    {
        windowPassed = true;

        // 更新连续满足条件的窗口数量
        ++consecutiveWindows_;

        // 判断是否达到静止候选条件
        if(consecutiveWindows_ >= config_.requiredWindows)
            isStaticCandidate = true;
    }
    // 不满足，连续计数清零
    else
        consecutiveWindows_ = 0;

    // 构造并返回判断结果
    StaticDetectionResult result{
        *nextDetectionTime_,
        meanAngularVelocityNorm,
        gravityError,
        consecutiveWindows_,
        windowPassed,
        isStaticCandidate
    };

    return result;
}
// 清空全部运行状态，保留检测配置
void StaticDetector::reset()
{
    window_.clear();

    previousTime_ = std::nullopt;
    nextDetectionTime_ = std::nullopt;
    consecutiveWindows_ = 0;
}
}
