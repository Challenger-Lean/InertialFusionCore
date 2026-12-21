#ifndef STATIC_DETECTOR_H
#define STATIC_DETECTOR_H
#include <optional>
#include "inertial_fusion/types/ImuSample.h"
#include <deque>
#include <cstddef>
namespace inertial_fusion::imu
{

// 检测参数结构体
struct StaticDetectorConfig
{
    // 检测窗口长度及检测周期
    double windowDuration {1.0};

    // 平均角速度模长阈值
    double gyroThreshold {0.0018};

    // 平均比力重力偏差阈值
    double gravityThreshold {0.02};

    // 连续满足条件的窗口数量
    std::size_t requiredWindows {3};

};

// 检测结果结构体
struct StaticDetectionResult
{
    // 本次检测的窗口结束时刻
    double time {};

    // 平均角速度模长
    double meanAngularVelocityNorm {};

    // 平均比力模长与重力的偏差
    double gravityError {};

    // 连续满足条件的次数
    std::size_t consecutiveWindows {};

    // 当前窗口是否满足两个判据
    bool windowPassed {};

    // 是否满足连续检测要求
    bool isStaticCandidate {};

};

class StaticDetector
{
public:
    explicit StaticDetector(StaticDetectorConfig config = {});

    // 输入一条 IMU 数据，仅在完成窗口检测时返回结果
    [[nodiscard]] std::optional<StaticDetectionResult> update(
        const ImuSample& sample
    );

    // 清空全部运行状态，保留检测配置
    void reset();

private:
    // 计算当前窗口特征并更新连续检测计数
    [[nodiscard]] StaticDetectionResult evaluateWindow();

    StaticDetectorConfig config_;

    std::deque<ImuSample> window_;

    std::optional<double> previousTime_;
    std::optional<double> nextDetectionTime_;

    std::size_t consecutiveWindows_{};
};






}



#endif
