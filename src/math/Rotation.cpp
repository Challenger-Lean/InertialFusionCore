#include "inertial_fusion/math/Rotation.h"
#include <cmath>

namespace inertial_fusion::math
{
[[nodiscard]] Eigen::Matrix3d rotationX(double angleRad)
{
    Eigen::Matrix3d Rx_rad;
    const double c {std::cos(angleRad)};
    const double s {std::sin(angleRad)};

    Rx_rad << 1, 0,  0,
              0, c, -s,
              0, s,  c;

    return Rx_rad;
}

[[nodiscard]] Eigen::Matrix3d rotationY(double angleRad)
{
    Eigen::Matrix3d Ry_rad;
    const double c {std::cos(angleRad)};
    const double s {std::sin(angleRad)};

    Ry_rad << c, 0, s,
              0, 1, 0,
             -s, 0, c;

    return Ry_rad;
}

[[nodiscard]] Eigen::Matrix3d rotationZ(double angleRad)
{
    Eigen::Matrix3d Rz_rad;
    const double c {std::cos(angleRad)};
    const double s {std::sin(angleRad)};

    Rz_rad << c, -s, 0,
              s,  c, 0,
              0,  0, 1;

    return Rz_rad;
}

[[nodiscard]] Eigen::Matrix3d headingToRotation(double headingRad)
{
    return rotationZ(-headingRad);
}

[[nodiscard]] Eigen::Matrix3d frdToRfu()
{
    Eigen::Matrix3d R_frdToRfu;
    R_frdToRfu << 0, 1,  0,
                  1, 0,  0,
                  0, 0, -1;

    return R_frdToRfu;
}
[[nodiscard]] Eigen::Matrix3d nedToEnu()
{
    return frdToRfu();
}
[[nodiscard]] bool isRotationMatrix(const Eigen::Matrix3d& matrix, double tolerance)
{
    // 检查输入
    if(!matrix.allFinite())
        return false;
    if(!std::isfinite(tolerance))
        return false;
    if(tolerance < 0)
        return false;

    // 条件1：正交性
    bool condition1 =
        (matrix.transpose()*matrix - Eigen::Matrix3d::Identity()).norm() <= tolerance;

    // 条件2：行列式为1
    bool condition2 = std::abs(matrix.determinant() - 1) <= tolerance;

    return condition1 && condition2;

}
}
