#include "inertial_fusion/types/ReferenceState.h"
#include "inertial_fusion/io/ReferenceReader.h"
#include "inertial_fusion/math/Rotation.h"
#include "inertial_fusion/math/Quaternion.h"
#include <fstream>
#include <sstream>
#include <string>
#include <cmath>
#include <stdexcept>
#include <Eigen/Geometry>
namespace
{
using namespace inertial_fusion::math;
using inertial_fusion::ReferenceState;

// 角度转弧度常量
constexpr double degToRad = EIGEN_PI/180;
constexpr double pi = EIGEN_PI;


// 欧拉角转换为四元数
[[nodiscard]] Eigen::Quaterniond convertReferenceAttitude(
    double rollRad,
    double pitchRad,
    double yawRad
)
{
    // 检查输入
    if(!(
        std::isfinite(rollRad) &&
        std::isfinite(pitchRad) &&
        std::isfinite(yawRad)
    ))
        throw std::invalid_argument("Euler angles are invalid");

    // 构造 FRD -> NED 旋转矩阵
    Eigen::Matrix3d R_frd_ned =
        rotationZ(yawRad) * rotationY(pitchRad) * rotationX(rollRad);

    // 构造RFU -> ENU 旋转矩阵，旋转项目内部数据的机体系到导航系
    // RFU -> FRD -> NED -> ENU
    Eigen::Matrix3d R_rfu_enu =
        nedToEnu() * R_frd_ned * frdToRfu().transpose();

    // 转换为四元数
    return rotationMatrixToQuaternion(R_rfu_enu);
}

// 提取原始数据
bool extractRawData(
    std::istringstream& iss,
    ReferenceState& state
)
{
    // 创建局部变量，暂存数据
    ReferenceState candidate {};
    double rollRad {};
    double pitchRad {};
    double yawRad {};

    // 逐个输入, 赋值成功
    if(
        iss >> candidate.week &&
        iss >> candidate.time &&
        iss >> candidate.latitude &&    // 之后需要转弧度
        iss >> candidate.longitude &&   // 之后需要转弧度
        iss >> candidate.height &&
        iss >> candidate.velocityEnu[1] &&
        iss >> candidate.velocityEnu[0] &&
        iss >> candidate.velocityEnu[2] &&  // 之后需要取反
        iss >> rollRad &&   // 之后需要转弧度
        iss >> pitchRad &&
        iss >> yawRad
    )
    {
    // 单位和坐标系转换
        // D(地) -> U(天)
        candidate.velocityEnu[2] = -candidate.velocityEnu[2];

        // 角度转弧度
        candidate.latitude *= degToRad;
        candidate.longitude *= degToRad;
        rollRad *= degToRad;
        pitchRad *= degToRad;
        yawRad *= degToRad;

        // 欧拉角转四元数，得到一个RFU -> ENU 的旋转四元数
        try
        {
        candidate.qbn = convertReferenceAttitude(rollRad, pitchRad, yawRad);
        }
        catch(const std::invalid_argument&)
        {
            return false;
        }
    // 检查有效性
        // 存在无效数据，返回false
        if(!(
            candidate.week >= 0 &&
            candidate.time >= 0 &&
            candidate.time < 604800 &&
            candidate.latitude >= -pi/2 &&
            candidate.latitude <= pi/2 &&
            candidate.longitude >= -pi &&
            candidate.longitude <= pi &&
            std::isfinite(candidate.height) &&
            candidate.velocityEnu.allFinite() &&
            candidate.qbn.coeffs().allFinite()
        ))
            return false;
    }
    //赋值失败，返回False
    else
    {
        return false;
    }

    std::string extra;
    // 存在多余输入，返回False
    if(iss >> extra)
        return false;

    // 数据有效，赋值，返回True
    state = candidate;
    return true;
}

}

namespace inertial_fusion::io
{
// 打开文件
[[nodiscard]] bool ReferenceReader::open(const std::string& filePath)
{
    // 预处理
        // 关闭之前打开的文件
        inputFile_.close();

        // 清理输入流状态
        inputFile_.clear();

        // 重置错误信息
        lastError_ = "";

        // 重置previousTime_
        previousTime_.reset();

    // 打开文件
    inputFile_.open(filePath);

    //成功，返回True
    if(inputFile_.is_open())
        return true;
    // 打开失败，记录错误后返回False
    else
    {
        lastError_ = "Failed to open file";
        return false;
    }
}

// 解析原始记录
[[nodiscard]] bool ReferenceReader::parseRecord(
    const std::string& line,
    ReferenceState& state
) const
{
    // 将字符串转换为输入流状态
    std::istringstream iss{line};

    // 提取并返回状态
    return extractRawData(iss, state);
}

// 读取下一条参考状态
[[nodiscard]] ReferenceReadStatus ReferenceReader::readNextState(
    ReferenceState& state)
{
    // 初始化
    std::string line;
    ReferenceState candidate {};

    // 行读取成功，解析数据
    if(std::getline(inputFile_, line))
    {
        // 解析成功
        if(parseRecord(line, candidate))
        {
            // 存在previousTime
            if(previousTime_.has_value())
                // 检查时间是否严格递增, 不是，记录错误后返回
                if(candidate.time <= *previousTime_)
                {
                    lastError_ = "Invalid time";
                    return ReferenceReadStatus::Error;
                }

            // 时间严格递增，或者previousTime没有值
            // ， 保存state值，更新previousTime
            state = candidate;
            previousTime_ = state.time;

            return ReferenceReadStatus::StateRead;
        }
        // 解析失败，记录错误后返回
        else
        {
            lastError_ = "Failed to parse raw data";
            return ReferenceReadStatus::Error;
        }

    }
    // 读取失败
    else
    {
        // 读到EOF
        if(inputFile_.eof())
            return ReferenceReadStatus::EndOfFile;
        // 读到错误
        else
        {
            lastError_ = "Failed to read next line";
            return ReferenceReadStatus::Error;
        }
    }


}
}
