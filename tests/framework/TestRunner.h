#ifndef TEST_RUNNER_H
#define TEST_RUNNER_H
#include <Eigen/Dense>
#include <string>
#include <string_view>
#include <cstddef>

namespace inertial_fusion::testing
{
class TestRunner
{
private:
    std::string suiteName_;

    std::size_t passedCount_;

    std::size_t failedCount_;

    double tolerance_ = 1e-12;

    // 记录成功并输出
    void recordPass(std::string_view name);

    // 记录失败并输出
    void recordFail(std::string_view name);

public:

// 构造函数
explicit TestRunner(std::string_view suiteName, double tolerance = 1e-12);

// 布尔值判断
void expectTrue(std::string_view name, bool condition);
void expectFalse(std::string_view name, bool condition);

// 标量相似比较
void expectNear(std::string_view name, double actual, double expected);
void expectNear(std::string_view name, double actual, double expected, double tolerance);

// 向量近似比较
void expectVectorNear(
    std::string_view name,
    const Eigen::VectorXd& actual,
    const Eigen::VectorXd& expected
);
void expectVectorNear(
    std::string_view name,
    const Eigen::VectorXd& actual,
    const Eigen::VectorXd& expected,
    double tolerance
);

// 矩阵近似比较
void expectMatrixNear(
    std::string_view name,
    const Eigen::MatrixXd& actual,
    const Eigen::MatrixXd& expected
);
void expectMatrixNear(
    std::string_view name,
    const Eigen::MatrixXd& actual,
    const Eigen::MatrixXd& expected,
    double tolerance
);

// 测试统计接口
[[nodiscard]] std::size_t passedCount() const;
[[nodiscard]] std::size_t failedCount() const;
[[nodiscard]] std::size_t totalCount() const;
[[nodiscard]] bool allPassed() const;
[[nodiscard]] int summary() const;
};



}

#endif
