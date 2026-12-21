#include "inertial_fusion/io/ImuReader.h"
#include "inertial_fusion/io/ReferenceReader.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include "framework/TestRunner.h"
#include "inertial_fusion/imu/StaticDetector.h"

#include <initializer_list>
#include <string>

using namespace inertial_fusion::imu;
using inertial_fusion::testing::TestRunner;


// 单次检测的预期结果
struct Expected
{
    double time;
    std::size_t count;
};


// 通用测试函数
// start     : 第一条 IMU 数据的时间戳
// duration  : 检测窗口长度
// expected  : 各次检测的预期结果
// gap       : 是否模拟数据中断
void check(
    TestRunner& test,
    const std::string& name,
    double start,
    double duration,
    std::initializer_list<Expected> expected,
    bool gap = false
)
{
    // 每个测试场景独立构造检测器
    StaticDetectorConfig config;
    config.windowDuration = duration;

    StaticDetector detector{config};

    // 指向下一条需要验证的预期结果
    auto next = expected.begin();

    // 模拟 200 Hz IMU，持续输入 5 秒
    for (int i = 0; i <= 1000; ++i)
    {
        // 模拟上层程序漏传 20 帧数据
        // 原始 IMU 的采样间隔仍然为 5 ms
        if (gap && i > 400 && i <= 420)
            continue;

        const double time = start + i * 0.005;

        // 非整秒启动时，在第一个残缺窗口内人为加入转动
        // 验证检测器是否正确排除了这些数据
        const bool turning =
            start > 100.0 && time < 100.0 + duration;

        const auto result = detector.update({
            time,
            0.005,
            {turning ? 1.0 : 0.001, 0.0, 0.0},
            {0.0, 0.0, 9.81}
        });

        // 当前尚未产生新的检测结果
        if (!result)
            continue;

        // 如果预期结果已经全部使用完毕，却仍然产生检测结果
        // 说明检测器出现了额外输出
        if (next == expected.end())
        {
            test.expectTrue(name + " unexpected output", false);
            return;
        }

        // 为每个检测窗口生成独立的测试名称
        const auto label =
            name + " t=" + std::to_string(next->time);

        // 检查计划检测时刻
        test.expectNear(
            label + " end",
            result->time,
            next->time
        );

        // 检查实际触发时刻
        // 允许最多一个采样周期内的时间差
        test.expectTrue(
            label + " trigger",
            time >= next->time &&
            time < next->time + 0.005
        );

        // 验证当前窗口判据、连续次数和静止候选状态
        test.expectTrue(
            label + " state",
            result->windowPassed &&
            result->consecutiveWindows == next->count &&
            result->isStaticCandidate ==
                (next->count >= config.requiredWindows)
        );

        // 移动到下一条预期检测结果
        ++next;
    }

    // 检查是否遗漏了预期的检测结果
    test.expectTrue(
        name + " complete",
        next == expected.end()
    );
}


// ============================================================
// 补充单元测试
// ============================================================

void testAdditionalCases(TestRunner& test)
{
    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    // 非法配置应当在构造阶段被拒绝
    const std::array invalidConfigs{
        StaticDetectorConfig{0.0},
        StaticDetectorConfig{1.0, -1.0},
        StaticDetectorConfig{1.0, 1.0, nan},
        StaticDetectorConfig{1.0, 1.0, 1.0, 0}
    };

    for (const auto& config : invalidConfigs)
    {
        bool rejected = false;

        try
        {
            StaticDetector detector{config};
        }
        catch (const std::invalid_argument&)
        {
            rejected = true;
        }

        test.expectTrue("invalid config", rejected);
    }

    // --------------------------------------------------------
    // 非均匀采样、转弯以及比力异常
    // --------------------------------------------------------

    StaticDetector detector;

    // 第3秒转弯，第5、6秒分别出现负、正比力偏差
    const std::array expectedCounts{
        1, 2, 0, 1, 0, 0, 1, 2, 3
    };

    int outputs = 0;

    for (int i = 0; i <= 1800; ++i)
    {
        const int window = i / 200;

        // 交替使用 6 ms 和 4 ms 的采样间隔
        // 平均采样频率仍然为 200 Hz
        const double time =
            100.0 + i * 0.005 + (i % 2 ? 0.001 : 0.0);

        const double dt = i % 2 ? 0.006 : 0.004;

        // [102, 103) 内模拟车辆转弯
        const double omega = window == 2 ? 0.1 : 0.001;

        // 分别验证重力偏差的两个方向
        const double force =
            window == 4 ? 9.71 :
            window == 5 ? 9.91 : 9.81;

        const auto result = detector.update({
            time,
            dt,
            {omega, 0.0, 0.0},
            {0.0, 0.0, force}
        });

        if (!result)
            continue;

        const int expected = expectedCounts.at(outputs++);

        test.expectTrue(
            "window " + std::to_string(outputs),
            i == outputs * 200 &&
            result->time == 100.0 + outputs &&
            result->consecutiveWindows ==
                static_cast<std::size_t>(expected) &&
            result->windowPassed == (expected > 0) &&
            result->isStaticCandidate == (expected >= 3)
        );

        const double expectedGravityError =
            (outputs == 5 || outputs == 6) ? 0.1 : 0.0;

        test.expectNear(
            "gravity error",
            result->gravityError,
            expectedGravityError,
            1e-10
        );
    }

    test.expectTrue("all windows", outputs == 9);

    // --------------------------------------------------------
    // 重置后重新启动
    // --------------------------------------------------------

    detector.reset();

    // 使用更早的时间戳重新输入数据
    // 验证之前的时间状态和连续计数已经被清空
    for (int i = 0; i < 200; ++i)
    {
        (void)detector.update({
            10.0 + i * 0.005,
            0.005,
            {0.0, 0.0, 0.0},
            {0.0, 0.0, 9.81}
        });
    }

    // 重复、倒序、非有限时间戳
    for (const double time : {10.995, 10.5, nan})
    {
        const auto result = detector.update({
            time,
            0.005,
            {1.0, 0.0, 0.0},
            {0.0, 0.0, 0.0}
        });

        test.expectFalse(
            "invalid time",
            result.has_value()
        );
    }

    // 非法采样时间间隔
    const auto invalid = detector.update({
        11.0,
        0.0,
        {1.0, 0.0, 0.0},
        {0.0, 0.0, 0.0}
    });

    test.expectFalse("invalid dt", invalid.has_value());

    // 前面的非法输入不应破坏正常检测
    const auto first = detector.update({
        11.0,
        0.005,
        {0.0, 0.0, 0.0},
        {0.0, 0.0, 9.81}
    });

    test.expectTrue(
        "reset and rejected samples",
        first && first->consecutiveWindows == 1
    );
}


// ============================================================
// ADIS16465 真实数据全程检测
// ============================================================

void testRealDataset(
    TestRunner& test,
    const char* imuPath,
    const char* referencePath
)
{
    using namespace inertial_fusion;
    using namespace inertial_fusion::io;

    // 与 Python 离线分析使用相同的完整整数秒区间
    constexpr int startTime = 357474;
    constexpr int endTime = 359089;

    // 保存每秒参考速度的最小值、最大值和样本数
    struct SpeedWindow
    {
        double min = 1e9;
        double max = 0.0;
        int count = 0;
    };

    std::array<SpeedWindow, endTime - startTime> windows{};

    // --------------------------------------------------------
    // 1. 读取参考轨迹，仅用于离线评价
    // --------------------------------------------------------

    ReferenceReader referenceReader;

    if (!referenceReader.open(referencePath))
        throw std::runtime_error(referenceReader.lastError());

    ReferenceState state{};
    ReferenceReadStatus referenceStatus;

    while ((referenceStatus = referenceReader.readNextState(state))
           == ReferenceReadStatus::StateRead)
    {
        if (state.time < startTime || state.time >= endTime)
            continue;

        // 时间戳映射到对应的整数秒窗口
        const int index =
            static_cast<int>(state.time) - startTime;

        auto& window = windows.at(index);

        const double speed = state.velocityEnu.norm();

        window.min = std::min(window.min, speed);
        window.max = std::max(window.max, speed);

        ++window.count;
    }

    if (referenceStatus != ReferenceReadStatus::EndOfFile)
        throw std::runtime_error(referenceReader.lastError());

    // --------------------------------------------------------
    // 2. 定义各运动类别的统计量
    // --------------------------------------------------------

    struct Statistics
    {
        int total = 0;
        int passed = 0;
        int candidate = 0;
    };

    std::array<Statistics, 4> stats{};

    const std::array names{
        "low", "slow", "moving", "mixed"
    };

    // --------------------------------------------------------
    // 3. 读取真实 IMU 数据，独立执行静止检测
    // --------------------------------------------------------

    ImuReader imuReader;

    if (!imuReader.open(imuPath))
        throw std::runtime_error(imuReader.lastError());

    StaticDetector detector;

    ImuSample sample{};
    ImuReadStatus imuStatus;

    int windowCount = 0;

    while ((imuStatus = imuReader.readNextSample(sample))
           == ImuReadStatus::SampleRead)
    {
        // 检测器只能接收 IMU 测量
        const auto result = detector.update(sample);

        if (!result)
            continue;

        // 检查检测时刻是否连续、是否符合整数秒对齐
        if (result->time != startTime + windowCount + 1)
            throw std::runtime_error("Unexpected detection time");

        const auto& reference = windows.at(windowCount++);

        if (reference.count == 0)
            throw std::runtime_error("Missing reference data");

        // ----------------------------------------------------
        // 4. 根据整个窗口内的参考速度进行分类
        // ----------------------------------------------------

        int group = 3;

        if (reference.max <= 0.1)
            group = 0;

        else if (reference.min >= 2.0)
            group = 2;

        else if (reference.min > 0.1 && reference.max < 2.0)
            group = 1;

        // 其余情况属于混合窗口
        auto& row = stats[group];

        ++row.total;

        row.passed += result->windowPassed;

        row.candidate += result->isStaticCandidate;

        // ----------------------------------------------------
        // 5. 输出首次确认以及潜在误判窗口
        // ----------------------------------------------------

        // 静止区间首次确认时输出一次
        // 非静止候选参考类别中，每次确认均输出
        if (result->isStaticCandidate &&
            (group != 0 || result->consecutiveWindows == 3))
        {
            std::cout
                << "end=" << result->time
                << " " << names[group]
                << " vmax=" << reference.max
                << " w=" << result->meanAngularVelocityNorm
                << " err=" << result->gravityError
                << '\n';
        }
    }

    if (imuStatus != ImuReadStatus::EndOfFile)
        throw std::runtime_error(imuReader.lastError());

    // --------------------------------------------------------
    // 6. 数据覆盖范围与分类一致性验证
    // --------------------------------------------------------

    test.expectTrue(
        "timeline",
        windowCount == endTime - startTime
    );

    // N1.4.1 Python 统计结果
    const std::array expected{
        96, 26, 1471, 22
    };

    std::cout << "\n";
    std::cout << "group total passed candidate\n";

    for (int i = 0; i < 4; ++i)
    {
        const auto& row = stats[i];

        std::cout
            << names[i] << " "
            << row.total << " "
            << row.passed << " "
            << row.candidate << '\n';

        test.expectTrue(
            names[i],
            row.total == expected[i]
        );
    }

    // 确认至少能够检测到真实低速候选窗口
    test.expectTrue(
        "low candidates",
        stats[0].candidate > 0
    );
}


// ============================================================
// 测试入口
// ============================================================

int main(int argc, char** argv)
{
    TestRunner test{"StaticDetector"};

    try
    {
        if (argc == 1)
        {
            // 保留原有的四组代表性测试
            check(
                test, "static", 100.0, 1.0,
                {{101, 1}, {102, 2}, {103, 3},
                 {104, 4}, {105, 5}}
            );

            check(
                test, "gap", 100.0, 1.0,
                {{101, 1}, {102, 2}, {104, 1}, {105, 2}},
                true
            );

            check(
                test, "offset", 100.003, 1.0,
                {{102, 1}, {103, 2}, {104, 3}, {105, 4}}
            );

            check(
                test, "two seconds", 100.003, 2.0,
                {{104, 1}}
            );

            // 新增批量测试
            testAdditionalCases(test);
        }
        else if (argc == 2 && std::string{argv[1]} == "--extra")
        {
            // 单独运行新增测试，避免重复执行原有测试
            testAdditionalCases(test);
        }
        else if (argc == 3)
        {
            // 真实数据全程回放
            testRealDataset(test, argv[1], argv[2]);
        }
        else
        {
            std::cerr
                << "Usage: test_static_detector "
                << "[--extra | IMU_FILE REF_FILE]\n";

            return 2;
        }
    }
    catch (const std::exception& exception)
    {
        std::cerr << "[ERROR] "
                  << exception.what() << '\n';

        return 1;
    }

    return test.summary();
}
