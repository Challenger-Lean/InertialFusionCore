#include "inertial_fusion/math/SO3.h"
#include "framework/TestRunner.h"
#include "inertial_fusion/math/Rotation.h"
#include <cmath>

namespace
{
using namespace inertial_fusion::math;
using inertial_fusion::testing::TestRunner;

constexpr double pi = EIGEN_PI;

void testSkew(TestRunner& test)
{
    Eigen::Matrix3d matrix;
    matrix << 0, -3, 2,
              3, 0, -1,
              -2, 1, 0;

    test.expectMatrixNear(
        "1",
        matrix,
        skew(Eigen::Vector3d{1,2,3})
    );
}

void testExpSO3(TestRunner& test)
{
    test.expectMatrixNear(
        "2",
        expSO3(Eigen::Vector3d{0,0,pi/2}),
        rotationZ(pi/2)
    );

    test.expectMatrixNear(
        "3",
        expSO3(Eigen::Vector3d::Zero()),
        Eigen::Matrix3d::Identity()
    );
}

void testRotationVectorToQuaternion(TestRunner& test)
{
    test.expectVectorNear(
        "4",
        rotationVectorToQuaternion(Eigen::Vector3d{0,0,0.002}).coeffs(),
        Eigen::Quaterniond{std::cos(0.001), 0, 0, std::sin(0.001)}.coeffs()
    );
}

void testSO3Navigation(TestRunner& test)
{
    using V = Eigen::Vector3d;
    using Q = Eigen::Quaterniond;

    // 5. 小角度旋转矩阵
    const V small{0, -0.00005, 0};

    test.expectMatrixNear(
        "Small angle R",
        expSO3(small),
        rotationY(small.y())
    );

    // 6. 小角度四元数
    test.expectMatrixNear(
        "Small angle q",
        rotationVectorToQuaternion(small).toRotationMatrix(),
        rotationY(small.y())
    );

    // 7. 零旋转向量
    test.expectVectorNear(
        "Zero increment",
        rotationVectorToQuaternion(V::Zero()).coeffs(),
        Q::Identity().coeffs()
    );

    // 8. 任意旋转轴
    const V phi{0.2, -0.4, 0.4};

    const Eigen::Matrix3d ref =
        Eigen::AngleAxisd(
            phi.norm(),
            phi.normalized()
        ).toRotationMatrix();

    test.expectMatrixNear(
        "Arbitrary axis",
        expSO3(phi),
        ref
    );

    // 9. 四元数与旋转矩阵一致性
    test.expectMatrixNear(
        "Quaternion vs matrix",
        rotationVectorToQuaternion(phi).toRotationMatrix(),
        expSO3(phi)
    );

    // 10. 模拟100 Hz IMU连续更新1秒
    const Q dq =
        rotationVectorToQuaternion(V{0, 0, 0.002});

    Q q = Q::Identity();

    for (int i = 0; i < 100; ++i)
        q = (q * dq).normalized();

    test.expectMatrixNear(
        "100 IMU steps",
        q.toRotationMatrix(),
        rotationZ(0.2)
    );

    // 11. 初始朝东，绕机体系X轴旋转
    const Q east{rotationZ(-pi / 2)};

    const Q next =
        east * rotationVectorToQuaternion(V{0.002, 0, 0});

    test.expectVectorNear(
        "Body X increment",
        next * V::UnitY(),
        V{std::cos(0.002), 0, std::sin(0.002)}
    );
}

}

int main()
{
    TestRunner test{"SO3"};

    testSkew(test);
    testExpSO3(test);
    testRotationVectorToQuaternion(test);

    testSO3Navigation(test);

    return test.summary();
}
