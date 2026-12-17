#include "inertial_fusion/math/Quaternion.h"
#include "framework/TestRunner.h"
#include "inertial_fusion/math/Rotation.h"
#include <cmath>
#include <stdexcept>

namespace
{
using namespace inertial_fusion::math;
using namespace inertial_fusion::testing;

constexpr double pi = EIGEN_PI;

void testUnitQuaternion(TestRunner& test)
{
    const Eigen::Quaterniond q = {1,0,0,0};

    test.expectTrue(
        "Unit quaternion",
        isUnitQuaternion(q));
}

void testAxisAngleToQuaternion(TestRunner& test)
{
    const Eigen::Vector3d v = {0,0,2};
    const Eigen::Quaterniond q = {std::sqrt(2)/2,0,0,std::sqrt(2)/2};

    test.expectVectorNear(
        "2",
        axisAngleToQuaternion(v, pi/2).coeffs(),
        q.coeffs()
    );
}

void testQuaternionToRotationMatrix(TestRunner& test)
{
    const Eigen::Quaterniond q = {std::sqrt(2)/2,0,0,std::sqrt(2)/2};
    const Eigen::Matrix3d Rz = rotationZ(pi/2);

    test.expectMatrixNear(
        "3",
        quaternionToRotationMatrix(q),
        Rz
    );
}

void testRotationMatrixToQuaternion(TestRunner& test)
{
    const Eigen::Quaterniond q = {0,0,1,0};
    const Eigen::Matrix3d Ry = rotationY(pi);
    const auto actual = rotationMatrixToQuaternion(Ry);

    test.expectTrue(
        "Y 180 deg",
        isSameRotation(actual, q)
    );
}

void testRotateVector(TestRunner& test)
{
    const Eigen::Quaterniond q = {std::sqrt(2)/2,0,0,std::sqrt(2)/2};
    const Eigen::Vector3d v = {1,2,3};
    const Eigen::Vector3d v_true = {-2,1,3};

    test.expectVectorNear(
        "5",
        rotateVector(q, v),
        v_true
    );
}

void testIsSameRotation(TestRunner& test)
{
    const Eigen::Quaterniond q = {0,0,1,0};
    const Eigen::Quaterniond q_negative = {0,0,-1,0};

    test.expectTrue(
        "6",
        isSameRotation(q,q_negative)
    );
}
void testNavigation(TestRunner& test)
{
    using V = Eigen::Vector3d;

    // 汽车水平朝东
    const auto east =
        axisAngleToQuaternion(V::UnitZ(), -pi / 2);

    test.expectVectorNear(
        "Heading east",
        rotateVector(east, V::UnitY()),
        V::UnitX()
    );

    // 不同姿态
    test.expectFalse(
        "Different attitudes",
        isSameRotation(east, Eigen::Quaterniond::Identity())
    );

    // 机体系绕自身X轴旋转0.002 rad
    const auto dq =
        axisAngleToQuaternion(V::UnitX(), 0.002);

    const Eigen::Quaterniond next = east * dq;

    test.expectVectorNear(
        "Body X increment",
        rotateVector(next, V::UnitY()),
        V{std::cos(0.002), 0, std::sin(0.002)}
    );

    // 拒绝非单位四元数
    bool rejected = false;

    try
    {
        rotateVector(
            Eigen::Quaterniond{0, 0, 0, 2},
            V::UnitX()
        );
    }
    catch (const std::invalid_argument&)
    {
        rejected = true;
    }

    test.expectTrue(
        "Reject non-unit quaternion",
        rejected
    );
}
}

int main()
{
    TestRunner test{"Quaternion"};

    testUnitQuaternion(test);
    testAxisAngleToQuaternion(test);
    testQuaternionToRotationMatrix(test);
    testRotationMatrixToQuaternion(test);
    testRotateVector(test);
    testIsSameRotation(test);

    testNavigation(test);

    return test.summary();
}
