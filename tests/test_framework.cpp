#include "framework/TestRunner.h"

#include <iostream>
#include <limits>
#include <stdexcept>

using inertial_fusion::testing::TestRunner;

int main()
{
    constexpr double nanValue{
        std::numeric_limits<double>::quiet_NaN()
    };

    constexpr double inf{
        std::numeric_limits<double>::infinity()
    };

    int errors{0};

    // 独立检查测试框架的统计结果及退出码
    auto verify = [&](const TestRunner& t,
                      const char* group,
                      std::size_t passed,
                      std::size_t failed,
                      int code)
    {
        const int result = t.summary();

        if (t.passedCount() != passed ||
            t.failedCount() != failed ||
            t.totalCount() != passed + failed ||
            t.allPassed() != (code == 0) ||
            result != code)
        {
            ++errors;
            std::cerr << "[SELF-TEST ERROR] "
                      << group << '\n';
        }
    };

    // ========================================
    // T6.1 All Passed
    // ========================================

    TestRunner good{"All passed"};

    good.expectTrue("true", true);
    good.expectFalse("false", false);

    good.expectNear("equal", 1.0, 1.0);
    good.expectNear("boundary", 1.0, 1.5, 0.5);

    const Eigen::Vector3d v{1, 2, 3};
    const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();

    good.expectVectorNear("vector", v, v);
    good.expectMatrixNear("matrix", I, I);

    verify(good, "T6.1", 6, 0, 0);

    // ========================================
    // T6.2 Mixed Results
    // ========================================

    TestRunner mixed{"Mixed"};

    mixed.expectTrue("first", true);
    mixed.expectTrue("wrong true", false);
    mixed.expectFalse("wrong false", true);

    mixed.expectNear("different", 1.0, 2.0);
    mixed.expectNear("after failures", 3.0, 3.0);

    verify(mixed, "T6.2", 2, 3, 1);

    // ========================================
    // T6.3 Invalid Inputs
    // ========================================

    TestRunner bad{"Invalid inputs"};

    bad.expectNear("NaN", nanValue, 0.0);
    bad.expectNear("Inf", 0.0, inf);

    bad.expectNear(
        "negative tolerance", 1.0, 1.0, -1.0
    );

    bad.expectNear(
        "infinite tolerance", 1.0, 99.0, inf
    );

    bad.expectVectorNear(
        "size",
        Eigen::Vector2d::Zero(),
        v
    );

    bad.expectMatrixNear(
        "shape",
        Eigen::Matrix2d::Identity(),
        I
    );

    const Eigen::Vector4d w{1, 2, 3, 4};

    bad.expectVectorNear("still running", w, w);

    verify(bad, "T6.3", 1, 6, 1);

    // ========================================
    // T6.4 Empty Test
    // ========================================

    TestRunner empty{"Empty"};

    verify(empty, "T6.4", 0, 0, 1);

    // ========================================
    // T6.5 Invalid Constructor Arguments
    // ========================================

    for (double tol : {-1.0, nanValue, inf})
    {
        try
        {
            TestRunner invalid{"Invalid constructor", tol};

            ++errors;

            std::cerr << "[SELF-TEST ERROR] "
                      << "T6.5 accepted " << tol << '\n';
        }
        catch (const std::invalid_argument&)
        {
            // 成功捕获预期异常
        }
        catch (...)
        {
            ++errors;

            std::cerr << "[SELF-TEST ERROR] "
                      << "T6.5 wrong exception\n";
        }
    }

    // ========================================
    // Final Result
    // ========================================

    std::cout << (errors == 0
        ? "[SELF-TEST] PASSED\n"
        : "[SELF-TEST] FAILED\n");

    return errors == 0 ? 0 : 1;
}
