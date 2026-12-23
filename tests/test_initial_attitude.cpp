#include "inertial_fusion/imu/InitialAttitude.h"
#include "framework/TestRunner.h"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

using inertial_fusion::imu::estimateInitialAttitude;
using inertial_fusion::testing::TestRunner;

using Vec = Eigen::Vector3d;

int main()
{
    TestRunner t{"InitialAttitude"};

    // 度转换为弧度的系数
    const double deg = std::acos(-1.0) / 180.0;

    // ========================================================
    // 正常输入检查
    // 输入航向、预期横滚角和俯仰角均使用度
    // ========================================================

    auto check = [&](
        std::string name,
        Vec f,
        double h,
        double roll,
        double pitch
    )
    {
        try
        {
            // 调用被测函数
            const auto q = estimateInitialAttitude(f, h * deg);

            // 1. 检查是否为单位四元数
            t.expectNear(
                name + " norm",
                q.norm(),
                1.0
            );

            // 2. 将车体系比力方向转换到导航系
            // 静止条件下应当指向 ENU 天向
            const Vec up = q * f.normalized();

            t.expectVectorNear(
                name + " up",
                up,
                Vec{0, 0, 1}
            );

            // 3. 从输出四元数恢复旋转矩阵
            const auto R = q.toRotationMatrix();

            // 验证横滚角
            t.expectNear(
                name + " roll",
                std::atan2(-R(2, 0), R(2, 2)) / deg,
                roll,
                1e-6
            );

            // 验证俯仰角
            t.expectNear(
                name + " pitch",
                std::asin(R(2, 1)) / deg,
                pitch,
                1e-6
            );

            // 验证航向角
            t.expectNear(
                name + " heading",
                std::atan2(R(0, 1), R(1, 1)) / deg,
                h,
                1e-6
            );
        }
        catch (const std::invalid_argument&)
        {
            // 正常输入不应该抛出异常
            t.expectTrue(
                name + " unexpected rejection",
                false
            );
        }
    };

    // ========================================================
    // T01：水平朝北
    // ========================================================

    check(
        "north",
        {0, 0, 9.81},
        0,
        0,
        0
    );

    // ========================================================
    // T02：水平朝东
    // ========================================================

    check(
        "east",
        {0, 0, 9.81},
        90,
        0,
        0
    );

    // ========================================================
    // T03：横滚30度、俯仰30度、航向60度
    // ========================================================

    check(
        "mixed",
        {
            -9.81 * std::sqrt(3.0) / 4,
            4.905,
            7.3575
        },
        60,
        30,
        30
    );

    // ========================================================
    // T04～T07：真实停车段平均比力
    // 预期角度来自 Python 离线实验
    // 航向统一设为0，仅验证倾斜角计算
    // ========================================================

    check(
        "S1",
        {-0.19107397, 0.00519661, 9.79966699},
        0,
        1.11701196,
        0.03037726
    );

    check(
        "S2",
        {-0.17520542, -0.06249998, 9.79961215},
        0,
        1.02427130,
        -0.36535775
    );

    check(
        "S3",
        {-0.18681607, -0.14040980, 9.79725578},
        0,
        1.09239519,
        -0.82093155
    );

    check(
        "S4",
        {-0.12636521, -0.11777954, 9.79873092},
        0,
        0.73884994,
        -0.68859781
    );

    // ========================================================
    // 非法输入检查
    // ========================================================

    auto reject = [&](
        std::string name,
        Vec f,
        double h
    )
    {
        bool caught = false;

        try
        {
            (void)estimateInitialAttitude(f, h);
        }
        catch (const std::invalid_argument&)
        {
            caught = true;
        }

        t.expectTrue(name, caught);
    };

    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double inf =
        std::numeric_limits<double>::infinity();

    // 零比力与极小比力
    reject("zero", {0, 0, 0}, 0);
    reject("tiny", {0, 0, 1e-8}, 0);

    // 比力方向接近车体Y轴，横滚角退化
    reject("vertical", {0, 9.81, 0}, 0);
    reject("near vertical", {1e-8, -9.81, 0}, 0);

    // 非法比力
    reject("nan force", {nan, 0, 9.81}, 0);
    reject("inf force", {0, inf, 9.81}, 0);

    // 非法航向角
    reject("nan heading", {0, 0, 9.81}, nan);
    reject("inf heading", {0, 0, 9.81}, inf);

    return t.summary();
}
