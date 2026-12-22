#include "inertial_fusion/io/ImuReader.h"
#include "inertial_fusion/imu/StaticDetector.h"
#include "inertial_fusion/imu/GyroBiasEstimator.h"

#include <iomanip>
#include <iostream>

using namespace inertial_fusion;

namespace
{
// Python 离线实验结果，仅用于验证
struct Reference
{
    int start;
    int count;
    Eigen::Vector3d bias;
};

const Reference refs[] = {
    {357777, 1003, {0.00103958, 0.00034401, -0.00086711}},
    {358161, 1002, {0.00087944, 0.00040258, -0.00076946}},
    {358795, 1003, {0.00099190, 0.00036629, -0.00070660}},
    {358863, 1003, {0.00094486, 0.00042382, -0.00076641}}
};
}

int main(int argc, char** argv)
{
    // ========================================================
    // 1. 打开真实 IMU 数据文件
    // ========================================================

    io::ImuReader reader;

    if (argc != 2 || !reader.open(argv[1]))
    {
        std::cerr << "Open failed: "
                  << reader.lastError() << '\n';

        return 2;
    }

    // ========================================================
    // 2. 创建静止检测器和零偏估计器
    // ========================================================

    imu::StaticDetector detector;
    imu::GyroBiasEstimator estimator;

    ImuSample sample{};

    int frames = 0;
    int stops = 0;
    int outputs = 0;

    // 独立统计估计窗口内的样本数量
    int sampleCount = 0;

    double start = 0.0;

    bool active = false;
    bool passed = true;

    std::cout << std::fixed << std::setprecision(9);

    // ========================================================
    // 3. 按时间顺序逐帧回放
    // ========================================================

    for (;;)
    {
        const auto status = reader.readNextSample(sample);

        if (status == io::ImuReadStatus::EndOfFile)
            break;

        if (status != io::ImuReadStatus::SampleRead)
        {
            std::cerr << "Read failed after "
                      << frames << " samples: "
                      << reader.lastError() << '\n';

            return 2;
        }

        ++frames;

        // 每一帧均送入静止检测器
        const auto result = detector.update(sample);

        // 当前停车段结束
        if (result && !result->isStaticCandidate)
            active = false;

        // 新的停车段首次确认
        if (result && result->isStaticCandidate && !active)
        {
            active = true;
            start = result->time;

            sampleCount = 0;
            ++stops;

            // 为验证下一停车段，重新初始化估计器
            estimator.reset();
        }

        // 独立统计左闭右开窗口内的样本
        if (active &&
            sample.time >= start &&
            sample.time < start + 5.0)
        {
            ++sampleCount;
        }

        // 每条 IMU 数据都调用零偏估计器
        const auto bias = estimator.update(result, sample);

        if (!bias)
            continue;

        ++outputs;

        // 检查是否存在额外输出或输出顺序错误
        if (!active || outputs != stops || outputs > 4)
        {
            std::cerr << "Unexpected output at "
                      << sample.time << '\n';

            return 1;
        }

        // ====================================================
        // 4. 对照 Python 离线实验
        // ====================================================

        const auto& ref = refs[outputs - 1];

        // 计算三个轴中的最大绝对误差
        const double maxError =
            (*bias - ref.bias).cwiseAbs().maxCoeff();

        const bool currentPassed =
            start == ref.start &&
            sampleCount == ref.count &&
            result.has_value() &&
            result->time == start + 5.0 &&
            sample.time >= start + 5.0 &&
            sample.time < start + 5.006 &&
            bias->allFinite() &&
            maxError <= 1e-8;

        passed = passed && currentPassed;

        // 输出本次估计结果
        std::cout << "\n======== S" << outputs
                  << " ========\n";

        std::cout << "Start time:    "
                  << start << '\n';

        std::cout << "Trigger time:  "
                  << sample.time << '\n';

        std::cout << "Sample count:  "
                  << sampleCount << '\n';

        std::cout << "Estimated:     "
                  << bias->transpose() << '\n';

        std::cout << "Python ref:    "
                  << ref.bias.transpose() << '\n';

        std::cout << "Max abs error: "
                  << maxError << '\n';

        std::cout << "Result:        "
                  << (currentPassed ? "PASS" : "FAIL")
                  << '\n';
    }

    // ========================================================
    // 5. 全程验收
    // ========================================================

    passed = passed &&
             frames == 324221 &&
             stops == 4 &&
             outputs == 4;

    std::cout << "\n================================\n";
    std::cout << "       GYRO BIAS REPLAY\n";
    std::cout << "================================\n";

    std::cout << "IMU frames:    " << frames << '\n';
    std::cout << "Static stops:  " << stops << '\n';
    std::cout << "Bias outputs:  " << outputs << '\n';

    std::cout << "Final result:  "
              << (passed ? "PASSED" : "FAILED")
              << '\n';

    return passed ? 0 : 1;
}
