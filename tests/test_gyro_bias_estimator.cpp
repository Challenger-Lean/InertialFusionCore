#include "inertial_fusion/imu/GyroBiasEstimator.h"
#include "inertial_fusion/imu/StaticDetector.h"
#include "inertial_fusion/types/ImuSample.h"
#include "framework/TestRunner.h"

#include <initializer_list>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using namespace inertial_fusion::imu;
using inertial_fusion::ImuSample;
using inertial_fusion::testing::TestRunner;

using Vec = Eigen::Vector3d;

// 两组不同的静止角速度，用于检查历史数据是否正确清空
const Vec a{0, 0, 0.0005};
const Vec b{0, 0, 0.001};

// 记录一次实际输出的帧索引和零偏结果
struct Event
{
    int frame;
    Vec bias;
};

using Log = std::vector<Event>;

// ============================================================
// 公共辅助函数：统一检查输出次数、输出时刻和零偏数值
// ============================================================

void check(
    TestRunner& t,
    std::string name,
    const Log& out,
    std::initializer_list<Event> expected
)
{
    // 先检查输出次数，防止漏输出和重复输出
    t.expectTrue(
        name + " count",
        out.size() == expected.size()
    );

    // 数量不一致时停止比较，避免访问不存在的元素
    if (out.size() != expected.size())
        return;

    std::size_t k{};

    for (const auto& e : expected)
    {
        const auto& got = out[k++];

        const auto label = name + " #" + std::to_string(k);

        // 检查输出时刻
        t.expectTrue(
            label + " frame",
            got.frame == e.frame
        );

        // 检查零偏估计结果
        t.expectVectorNear(
            label + " bias",
            got.bias,
            e.bias
        );
    }
}

// ============================================================
// T01～T03：静止检测器与零偏估计器联合测试
// ============================================================

void integration(TestRunner& t)
{
    for (int id : {1, 2, 3})
    {
        // 每组测试使用独立对象，避免相互影响
        StaticDetector detector;

        GyroBiasEstimator est{id == 2 ? 3 : 1};

        Log out;

        // T02 运行12秒，其余运行8秒
        const int last = id == 2 ? 1200 : 800;

        for (int i = 0; i <= last; ++i)
        {
            Vec w = a;

            // T02：4.5～5秒发生明显转动
            // 5秒后恢复静止，并使用另一组零偏
            if (id == 2 && i >= 450)
                w = i < 500 ? Vec{0, 0, 1} : b;

            // T03：主动重置后更换零偏
            if (id == 3 && i > 500)
                w = b;

            const ImuSample s{
                i * 0.01,
                0.01,
                w,
                {0, 0, 9.81}
            };

            // 每帧依次执行静止检测和零偏估计
            // 仅记录真正产生的估计结果
            if (auto v = est.update(detector.update(s), s))
                out.push_back({i, *v});

            // T03：在5秒对应的更新完成后主动重置估计器
            // 检测器继续保持原有状态
            if (id == 3 && i == 500)
                est.reset();
        }

        // T01：3秒确认静止，4秒完成估计
        if (id == 1)
            check(t, "T01 static", out, {{400, a}});

        // T02：5秒失去候选，8秒重新确认，11秒完成估计
        if (id == 2)
            check(t, "T02 restart", out, {{1100, b}});

        // T03：4秒和7秒分别输出一次
        if (id == 3)
            check(t, "T03 reset", out, {{400, a}, {700, b}});
    }
}

// ============================================================
// 构造静止检测结果
// 后续单独测试零偏估计器，避免依赖检测器内部判据
// ============================================================

StaticDetectionResult detection(double time, bool ok = true)
{
    StaticDetectionResult r{};

    r.time = time;

    r.windowPassed = ok;
    r.isStaticCandidate = ok;

    r.consecutiveWindows = ok ? 3 : 0;

    return r;
}

// ============================================================
// 构造参数、默认估计时长、均值和时间窗口边界
// ============================================================

void boundaries(TestRunner& t)
{
    // --------------------------------------------------------
    // T04：拒绝零时长和负时长
    // --------------------------------------------------------

    for (int d : {0, -1})
    {
        bool rejected = false;

        try
        {
            GyroBiasEstimator est{d};
        }
        catch (const std::invalid_argument&)
        {
            rejected = true;
        }

        t.expectTrue(
            "reject duration " + std::to_string(d),
            rejected
        );
    }

    // --------------------------------------------------------
    // T05：默认5秒估计时长，真实零偏恰好为零
    // --------------------------------------------------------

    GyroBiasEstimator est;

    Log out;

    for (int i = 0; i <= 600; ++i)
    {
        // 5秒之前角速度为零
        // 5秒开始改变角速度，检查右边界是否被错误纳入
        const Vec w = i < 500 ? Vec{0, 0, 0} : a;

        std::optional<StaticDetectionResult> r;

        // 每秒模拟一次静止检测结果
        if (i % 100 == 0)
            r = detection(i / 100);

        if (auto v = est.update(
                r,
                {i * 0.01, 0.01, w, {0, 0, 9.81}}
            ))
        {
            out.push_back({i, *v});
        }
    }

    check(
        t,
        "default zero",
        out,
        {{500, Vec::Zero()}}
    );

    // --------------------------------------------------------
    // T06：非固定采样间隔、实际触发时间与计划时间不同
    // --------------------------------------------------------

    GyroBiasEstimator one{1};

    out.clear();

    for (int i = 0; i <= 100; ++i)
    {
        // 让采样间隔交替变化
        // 首次确认由10.002秒的样本触发，但计划起点为10秒
        double time = 10 + i * 0.01
                    + (i % 2 ? 0.005 : 0.002);

        // 计划结束时刻11秒，实际触发时刻11.001秒
        if (i == 100)
            time = 11.001;

        // 两组角速度各出现50次
        // 算术平均值应为 (2, -2, 1)
        Vec w = i % 2
            ? Vec{3, -1, 2}
            : Vec{1, -3, 0};

        // 窗口外样本设置较大数值，便于发现越界累加
        if (i == 100)
            w = Vec{99, 99, 99};

        std::optional<StaticDetectionResult> r;

        if (i == 0 || i == 100)
            r = detection(i == 0 ? 10 : 11);

        const double dt = i == 100
            ? 0.006
            : (i % 2 ? 0.013 : 0.007);

        if (auto v = one.update(
                r,
                {time, dt, w, {0, 0, 9.81}}
            ))
        {
            out.push_back({i, *v});
        }
    }

    check(
        t,
        "irregular",
        out,
        {{100, {2, -2, 1}}}
    );
}

// ============================================================
// T07～T15：异常输入、状态清理与恢复
// ============================================================

void recovery(TestRunner& t)
{
    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double inf =
        std::numeric_limits<double>::infinity();

    // 每种异常单独建立一个估计器
    for (std::string mode : {
            "none",
            "negative",
            "nanTime",
            "infTime",
            "nanGyro",
            "infGyro",
            "repeat",
            "reverse",
            "gap",
            "failed",
            "missing"
        })
    {
        GyroBiasEstimator est{1};

        Log out;

        for (int i = 0; i <= 400; ++i)
        {
            // 模拟调用者漏传10帧数据
            if (mode == "gap" && i >= 50 && i < 60)
                continue;

            ImuSample s{
                i * 0.01,
                0.01,
                i < 100 ? a : b,
                {0, 0, 9.81}
            };

            std::optional<StaticDetectionResult> r;

            // none 场景全程不提供静止检测结果
            if (mode != "none" && i % 100 == 0)
                r = detection(i / 100);

            // 在第一次估计过程中注入异常
            if (i == 50)
            {
                if (mode == "negative")
                    s.time = -1;

                if (mode == "nanTime")
                    s.time = nan;

                if (mode == "infTime")
                    s.time = inf;

                if (mode == "nanGyro")
                    s.angularVelocity.x() = nan;

                if (mode == "infGyro")
                    s.angularVelocity.y() = inf;

                // 与上一帧时间戳完全相同
                if (mode == "repeat")
                    s.time = 49 * 0.01;

                // 时间戳倒序
                if (mode == "reverse")
                    s.time = 0.48;
            }

            // 恰好在估计结束时失去静止候选资格
            if (i == 100 && mode == "failed")
                r = detection(1, false);

            // 故意丢失计划结束时刻的检测结果
            if (i == 100 && mode == "missing")
                r.reset();

            if (auto v = est.update(r, s))
                out.push_back({i, *v});
        }

        // 全程没有检测结果，不允许输出
        if (mode == "none")
        {
            check(t, mode, out, {});
        }
        // 1秒检测结果丢失
        // 2秒发现旧窗口已经过期
        // 3秒重新开始，4秒完成
        else if (mode == "missing")
        {
            check(t, mode, out, {{400, b}});
        }
        // 1秒候选失效
        // 2秒重新开始，3秒完成
        else if (mode == "failed")
        {
            check(t, mode, out, {{300, b}});
        }
        // 其余异常发生在0.5秒附近
        // 1秒重新开始，2秒完成
        else
        {
            check(t, mode, out, {{200, b}});
        }
    }
}

} // namespace

int main()
{
    TestRunner t{"GyroBiasEstimator"};

    integration(t);
    boundaries(t);
    recovery(t);

    return t.summary();
}
