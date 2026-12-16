#include "TestRunner.h"
#include <iostream>
#include <cmath>
#include <stdexcept>
#include <iomanip>

namespace inertial_fusion::testing
{
// 构造函数
TestRunner::TestRunner(std::string_view suiteName, double tolerance)
    :suiteName_{suiteName}, passedCount_{0}, failedCount_{0}, tolerance_{tolerance}
{
    std::cout << std::defaultfloat << std::setprecision(17);

    if (!std::isfinite(tolerance_) || tolerance_ < 0.0)
    {
        throw std::invalid_argument(
            "TestRunner tolerance must be finite and non-negative");
    }
}

// 记录成功并输出
void TestRunner::recordPass(std::string_view name)
{
    ++passedCount_;
    std::cout << "[PASS] " << name << '\n';
}

// 记录失败并输出
void TestRunner::recordFail(std::string_view name)
{
    ++failedCount_;
    std::cout << "[FAIL] " << name << '\n';
}

// 判断真条件
void TestRunner::expectTrue(std::string_view name, bool condition)
{
    if(condition)
        TestRunner::recordPass(name);
    else
    {
        TestRunner::recordFail(name);
        std::cout << "Expecting a true result, but the result is false.\n";
    }
}

// 判断假条件
void TestRunner::expectFalse(std::string_view name, bool condition)
{
    if(!condition)
        TestRunner::recordPass(name);
    else
    {
        TestRunner::recordFail(name);
        std::cout << "Expecting a false result, but the result is true.\n";
    }
}

// 标量相等的重载，加了输入容差
void TestRunner::expectNear(std::string_view name, double actual, double expected, double tolerance)
{
    // 输入检查
    if(!std::isfinite(actual))
    {
        TestRunner::recordFail(name);
        std::cout << "Invalid number: " << actual << '\n';
        return;
    }
    if(!std::isfinite(expected))
    {
        TestRunner::recordFail(name);
        std::cout << "Invalid number: " << expected << '\n';
        return;
    }
    if(!std::isfinite(tolerance))
    {
        TestRunner::recordFail(name);
        std::cout << "Invalid tolerance: " << tolerance << '\n';
        return;
    }
    if(tolerance < 0)
    {
        TestRunner::recordFail(name);
        std::cout << "Invalid tolerance: " << tolerance << '\n';
        return;
    }

    if(std::abs(actual - expected) <= tolerance)
        TestRunner::recordPass(name);
    else
    {
        TestRunner::recordFail(name);
        std::cout << "Actual value and expected value are not equal.\n";
        std::cout << "Expect: " << expected << '\n'
                  << "Actual: " << actual << '\n';
    }

}

// 判断标量是否相等
void TestRunner::expectNear(std::string_view name, double actual, double expected)
{
    TestRunner::expectNear(name, actual, expected, tolerance_);
}

// 判断向量相等的重载，加了输入容差
void TestRunner::expectVectorNear(
    std::string_view name,
    const Eigen::VectorXd& actual,
    const Eigen::VectorXd& expected,
    double tolerance
)
{
    // 输入检查
    if(!actual.allFinite())
    {
        TestRunner::recordFail(name);
        std::cout << "Invalid vector: " << actual << '\n';
        return;
    }
    if(!expected.allFinite())
    {
        TestRunner::recordFail(name);
        std::cout << "Invalid vector: " << expected << '\n';
        return;
    }
    if(!std::isfinite(tolerance))
    {
        TestRunner::recordFail(name);
        std::cout << "Invalid tolerance: " << tolerance << '\n';
        return;
    }
    if(tolerance < 0)
    {
        TestRunner::recordFail(name);
        std::cout << "Invalid tolerance: " << tolerance << '\n';
        return;
    }
    // 维度检查
    if(actual.size() != expected.size())
    {
        TestRunner::recordFail(name);
        std::cout << "The dimensions of the two vectors do not match.\n"
                  << "Expect: " << expected << '\n'
                  << "Actual: " << actual << '\n';
        return;
    }

    if((actual - expected).blueNorm() <= tolerance)
        TestRunner::recordPass(name);
    else
    {
        TestRunner::recordFail(name);
        std::cout << "Actual vector and expected vector are not equal.\n"
                  << "Expect: " << expected << '\n'
                  << "Actual: " << actual << '\n';
    }
}

// 判断向量是否相等
void TestRunner::expectVectorNear(
    std::string_view name,
    const Eigen::VectorXd& actual,
    const Eigen::VectorXd& expected
)
{
    TestRunner::expectVectorNear(name, actual, expected, tolerance_);
}

// 判断矩阵是否相等的重载，加了输入容差
void TestRunner::expectMatrixNear(
    std::string_view name,
    const Eigen::MatrixXd& actual,
    const Eigen::MatrixXd& expected,
    double tolerance
)
{
    // 输入检查
    if(!actual.allFinite())
    {
        TestRunner::recordFail(name);
        std::cout << "Invalid matrix: " << actual << '\n';
        return;
    }
    if(!expected.allFinite())
    {
        TestRunner::recordFail(name);
        std::cout << "Invalid matrix: " << expected << '\n';
        return;
    }
    if(!std::isfinite(tolerance))
    {
        TestRunner::recordFail(name);
        std::cout << "Invalid tolerance: " << tolerance << '\n';
        return;
    }
    if(tolerance < 0)
    {
        TestRunner::recordFail(name);
        std::cout << "Invalid tolerance: " << tolerance << '\n';
        return;
    }
    // 维度检查
    if(!(actual.rows() == expected.rows() && actual.cols() == expected.cols()))
    {
        TestRunner::recordFail(name);
        std::cout << "The dimensions of the two matrices do not match.\n"
                  << "Expect: " << expected << '\n'
                  << "Actual: " << actual << '\n';
        return;
    }

    if((actual - expected).blueNorm() <= tolerance)
        TestRunner::recordPass(name);
    else
    {
        TestRunner::recordFail(name);
        std::cout << "The two matrices are not equal.\n"
                  << "Expect: " << expected << '\n'
                  << "Actual: " << actual << '\n';
    }
}

// 判断矩阵是否相等
void TestRunner::expectMatrixNear(
    std::string_view name,
    const Eigen::MatrixXd& actual,
    const Eigen::MatrixXd& expected
)
{
    TestRunner::expectMatrixNear(name, actual, expected, tolerance_);
}

// 测试统计接口
[[nodiscard]] std::size_t TestRunner::passedCount() const {return passedCount_;}
[[nodiscard]] std::size_t TestRunner::failedCount() const {return failedCount_;}
[[nodiscard]] std::size_t TestRunner::totalCount() const    {return passedCount_ + failedCount_;}

[[nodiscard]] bool TestRunner::allPassed() const
{
    if(passedCount_ == 0)
        return false;

    if(failedCount_)
        return false;

    return true;
}

[[nodiscard]] int TestRunner::summary() const
{
    if(totalCount() == 0)
    {
        std::cout << "NO test.\n";
        return 1;
    }

    std::cout << "========================================\n"
              << "             TEST SUMMARY\n"
              << "========================================\n"
              << "\n"
              << "Suite:     " << suiteName_ << '\n'
              << "Total:     " << totalCount() << '\n'
              << "Passed:    " << passedCount() << '\n'
              << "Failed:    " << failedCount() << '\n'
              << '\n';

    if(TestRunner::allPassed())
    {
        std::cout << "Result:    PASSED\n";
        std::cout << "========================================\n";
        return 0;
    }

    else
    {
        std::cout << "Result:    FAILED\n";
        std::cout << "========================================\n";
        return 1;
    }
}
}
