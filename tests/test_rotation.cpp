#include "inertial_fusion/math/Rotation.h"
#include "framework/TestRunner.h"

#include <cmath>
#include <limits>
#include <string>


namespace
{
using namespace inertial_fusion::math;
using inertial_fusion::testing::TestRunner;
using Eigen::Matrix3d;
using Eigen::Vector3d;

constexpr double pi = EIGEN_PI;

// ========================================
// T1 Basic Rotations (9 tests)
// ========================================

void testBasicRotations(TestRunner& test)
{
    const Vector3d v{2, 3, 4};

    // Rotation X
    test.expectVectorNear(
        "X 0",
        rotationX(0) * v,
        v
    );

    test.expectVectorNear(
        "X +90",
        rotationX(pi / 2) * v,
        Vector3d{2, -4, 3}
    );

    test.expectVectorNear(
        "X -90",
        rotationX(-pi / 2) * v,
        Vector3d{2, 4, -3}
    );

    // Rotation Y
    test.expectVectorNear(
        "Y 0",
        rotationY(0) * v,
        v
    );

    test.expectVectorNear(
        "Y +90",
        rotationY(pi / 2) * v,
        Vector3d{4, 3, -2}
    );

    test.expectVectorNear(
        "Y -90",
        rotationY(-pi / 2) * v,
        Vector3d{-4, 3, 2}
    );

    // Rotation Z
    test.expectVectorNear(
        "Z 0",
        rotationZ(0) * v,
        v
    );

    test.expectVectorNear(
        "Z +90",
        rotationZ(pi / 2) * v,
        Vector3d{-3, 2, 4}
    );

    test.expectVectorNear(
        "Z -90",
        rotationZ(-pi / 2) * v,
        Vector3d{3, -2, 4}
    );
}

// ========================================
// T2 Rotation Properties (12 tests)
// ========================================

void testRotationProperties(TestRunner& test)
{
    const Vector3d v{2, 3, 4};

    const auto checkAxis = [&](
        const std::string& axis,
        auto rotate,
        double angle)
    {
        const Matrix3d R = rotate(angle);

        test.expectMatrixNear(
            axis + " orthogonality",
            R.transpose() * R,
            Matrix3d::Identity()
        );

        test.expectNear(
            axis + " determinant",
            R.determinant(),
            1.0
        );

        test.expectMatrixNear(
            axis + " inverse",
            rotate(-angle),
            R.transpose()
        );

        test.expectNear(
            axis + " length",
            (R * v).norm(),
            v.norm()
        );
    };

    checkAxis("X 30", rotationX, pi / 6);
    checkAxis("Y 45", rotationY, pi / 4);
    checkAxis("Z 60", rotationZ, pi / 3);
}

// ========================================
// T3 Heading Rotation (5 tests)
// ========================================

void testHeadingRotation(TestRunner& test)
{
    const Vector3d right{1, 0, 0};
    const Vector3d forward{0, 1, 0};

    const double k{std::sqrt(0.5)};

    test.expectVectorNear(
        "Heading 0",
        headingToRotation(0) * right,
        Vector3d{1, 0, 0}
    );

    test.expectVectorNear(
        "Heading 90",
        headingToRotation(pi / 2) * forward,
        Vector3d{1, 0, 0}
    );

    test.expectVectorNear(
        "Heading 180",
        headingToRotation(pi) * forward,
        Vector3d{0, -1, 0}
    );

    test.expectVectorNear(
        "Heading 270",
        headingToRotation(3 * pi / 2) * forward,
        Vector3d{-1, 0, 0}
    );

    test.expectVectorNear(
        "Heading 45",
        headingToRotation(pi / 4) * forward,
        Vector3d{k, k, 0}
    );
}

// ========================================
// T4 Frame Conversion (4 tests)
// ========================================

void testFrameConversion(TestRunner& test)
{
    const Matrix3d body = frdToRfu();
    const Matrix3d nav = nedToEnu();

    test.expectVectorNear(
        "FRD to RFU",
        body * Vector3d{3, -2, 5},
        Vector3d{-2, 3, -5}
    );

    test.expectVectorNear(
        "NED to ENU",
        nav * Vector3d{4, 7, -2},
        Vector3d{7, 4, 2}
    );

    test.expectMatrixNear(
        "Body frame round trip",
        body * body,
        Matrix3d::Identity()
    );

    test.expectMatrixNear(
        "Navigation frame round trip",
        nav * nav,
        Matrix3d::Identity()
    );
}

// ========================================
// T5 Valid Rotation Matrix (6 tests)
// ========================================

void testValidRotationMatrix(TestRunner& test)
{
    test.expectTrue(
        "Identity matrix",
        isRotationMatrix(Matrix3d::Identity())
    );

    test.expectTrue(
        "Valid rotation X",
        isRotationMatrix(rotationX(pi / 6))
    );

    test.expectTrue(
        "Valid rotation Y",
        isRotationMatrix(rotationY(pi / 4))
    );

    test.expectTrue(
        "Valid rotation Z",
        isRotationMatrix(rotationZ(pi / 3))
    );

    test.expectTrue(
        "Valid FRD to RFU",
        isRotationMatrix(frdToRfu())
    );

    test.expectTrue(
        "Zero tolerance",
        isRotationMatrix(Matrix3d::Identity(), 0.0)
    );
}

// ========================================
// T6 Invalid Rotation Matrix (8 tests)
// ========================================

void testInvalidRotationMatrix(TestRunner& test)
{
    constexpr double nanValue{
        std::numeric_limits<double>::quiet_NaN()
    };

    constexpr double inf{
        std::numeric_limits<double>::infinity()
    };

    const Matrix3d I = Matrix3d::Identity();

    const Matrix3d reflection =
        Vector3d{1, 1, -1}.asDiagonal();

    const Matrix3d scaling =
        Vector3d{2, 0.5, 1}.asDiagonal();

    test.expectFalse(
        "Zero matrix",
        isRotationMatrix(Matrix3d::Zero())
    );

    test.expectFalse(
        "Reflection matrix",
        isRotationMatrix(reflection)
    );

    test.expectFalse(
        "Scaling with determinant one",
        isRotationMatrix(scaling)
    );

    Matrix3d invalid = I;

    invalid(0, 1) = nanValue;

    test.expectFalse(
        "NaN entry",
        isRotationMatrix(invalid)
    );

    invalid(0, 1) = inf;

    test.expectFalse(
        "Infinite entry",
        isRotationMatrix(invalid)
    );

    test.expectFalse(
        "Negative tolerance",
        isRotationMatrix(I, -1.0)
    );

    test.expectFalse(
        "NaN tolerance",
        isRotationMatrix(I, nanValue)
    );

    test.expectFalse(
        "Infinite tolerance",
        isRotationMatrix(I, inf)
    );
}

} // namespace inertial_fusion::math

// ========================================
// Main
// ========================================

int main()
{
    using namespace inertial_fusion::math;

    TestRunner test{"Rotation Test"};

    testBasicRotations(test);
    testRotationProperties(test);
    testHeadingRotation(test);
    testFrameConversion(test);
    testValidRotationMatrix(test);
    testInvalidRotationMatrix(test);

    return test.summary();
}
