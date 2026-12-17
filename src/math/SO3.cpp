#include "inertial_fusion/math/SO3.h"
#include <stdexcept>

namespace inertial_fusion::math
{

// 向量转换为反对称矩阵
Eigen::Matrix3d skew(const Eigen::Vector3d& v)
{
    // 检查输入
    if(!v.allFinite())
        throw std::invalid_argument("Input vector is invalid");

    Eigen::Matrix3d matrix;
    matrix << 0, -v[2], v[1],
             v[2], 0, -v[0],
             -v[1], v[0], 0;

    return matrix;
}

// 旋转向量转换为旋转矩阵
Eigen::Matrix3d expSO3(const Eigen::Vector3d& rotationVector)
{
    // 检查输入
    if(!rotationVector.allFinite())
        throw std::invalid_argument("Input vector is invalid");

    // 输入零向量，返回单位矩阵，表示没有旋转
    if(rotationVector == Eigen::Vector3d{0,0,0})
        return Eigen::Matrix3d::Identity();

    // 计算旋转角
    double rotationAngle_rad = rotationVector.blueNorm();

    // 定义罗德里格斯公式转换后的旋转矩阵
    Eigen::Matrix3d rotationMatrix;

    // 定义旋转向量的反对称矩阵
    const Eigen::Matrix3d Phi = skew(rotationVector);

    //
    double squaredRotationAngle = rotationAngle_rad * rotationAngle_rad;

    // 角度如果非常小,罗德里格斯系数需要泰勒展开近似
    if(rotationAngle_rad < 1e-4)
    {
        double A =
            1 - squaredRotationAngle / 6.0 + squaredRotationAngle * squaredRotationAngle / 120.0;

        double B =
            0.5 - squaredRotationAngle / 24.0 + squaredRotationAngle * squaredRotationAngle / 720.0;

        rotationMatrix =
            Eigen::Matrix3d::Identity() + A * Phi + B * Phi * Phi;
    }
    else
    {
        double A = std::sin(rotationAngle_rad) / rotationAngle_rad;
        double B = (1 - std::cos(rotationAngle_rad)) / squaredRotationAngle;
        rotationMatrix =
            Eigen::Matrix3d::Identity() + A * Phi + B * Phi * Phi;
    }

    return rotationMatrix;
}
// 旋转向量转换为四元数
Eigen::Quaterniond rotationVectorToQuaternion(
    const Eigen::Vector3d& rotationVector
)
{
    // 检查输入
    if(!rotationVector.allFinite())
        throw std::invalid_argument("Input vector is invalid");

    // 输入零向量表示没有旋转
    if(rotationVector == Eigen::Vector3d{0,0,0})
        return Eigen::Quaterniond{1,0,0,0};

    // 计算旋转角度
    double rotationAngle_rad = rotationVector.blueNorm();

    // 定义转换后的旋转四元数
    Eigen::Quaterniond q;

    // 旋转角度的平方
    double squareRotationAngle = rotationAngle_rad * rotationAngle_rad;

    // 如果旋转角度太小，需要使用泰勒展开近似
    if(rotationAngle_rad < 1e-4)
    {
        // 计算cos(θ/2)
        double A = 1 - squareRotationAngle / 8 + squareRotationAngle * squareRotationAngle / 384;

        // 计算sin(θ/2)/θ
        double B = 0.5 - squareRotationAngle / 48 + squareRotationAngle * squareRotationAngle /3840;

        q = Eigen::Quaterniond{A, B*rotationVector[0], B*rotationVector[1], B*rotationVector[2]}.normalized();
    }
    else
    {
        // 计算cos(θ/2)
        double A = std::cos(rotationAngle_rad / 2);

        // 计算sin(θ/2)/θ
        double B = std::sin(rotationAngle_rad / 2) / rotationAngle_rad;

        q = Eigen::Quaterniond{A, B*rotationVector[0], B*rotationVector[1], B*rotationVector[2]}.normalized();
    }

    return q;
}
}
