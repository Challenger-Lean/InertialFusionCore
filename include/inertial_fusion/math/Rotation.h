#ifndef ROTATION_H
#define ROTATION_H
#include <Eigen/Dense>

namespace inertial_fusion::math
{

    // 绕X轴主动旋转
[[nodiscard]] Eigen::Matrix3d rotationX(double angleRad);

    // 绕Y轴主动旋转
[[nodiscard]] Eigen::Matrix3d rotationY(double angleRad);

    // 绕Z轴主动旋转
[[nodiscard]] Eigen::Matrix3d rotationZ(double angleRad);

    // 水平RFU -> ENU, 根据水平航向角构造RFU到ENU的旋转矩阵
[[nodiscard]] Eigen::Matrix3d headingToRotation(double headingRad);

    // FRD -> RFU 换轴矩阵
[[nodiscard]] Eigen::Matrix3d frdToRfu();

    // NED -> ENU 换轴矩阵
[[nodiscard]] Eigen::Matrix3d nedToEnu();

    // 判断旋转矩阵是否合法
[[nodiscard]] bool isRotationMatrix(const Eigen::Matrix3d& matrix, double tolerance = 1e-12);



}
#endif
