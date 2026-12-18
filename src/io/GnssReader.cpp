#include "inertial_fusion/io/GnssReader.h"
#include "inertial_fusion/types/GnssMeasurement.h"
#include <fstream>
#include <sstream>
#include <string>
#include <cmath>
namespace
{
using inertial_fusion::GnssMeasurement;

// 角度转换常量
constexpr double angleToRad = EIGEN_PI / 180.0;

// 提取原始数据并检查有效性，返回提取状态
bool extractRawData(
    std::istringstream& iss,
    GnssMeasurement& measurement
)
{
    if(
        iss >> measurement.time
            >> measurement.latitude
            >> measurement.longitude
            >> measurement.height
            >> measurement.positionStdEnu[1]
            >> measurement.positionStdEnu[0]
            >> measurement.positionStdEnu[2]
    )
    {
        std::string extra;
        if(!(iss >> extra))
        {
            // 读取完成且不存在多余字段
                // 经纬度的单位由角度转换为弧度
                measurement.latitude *= angleToRad;
                measurement.longitude *= angleToRad;

            // 检查数值有效性
            if(
                std::isfinite(measurement.time) &&
                std::isfinite(measurement.latitude) &&
                std::isfinite(measurement.longitude) &&
                std::isfinite(measurement.height) &&
                measurement.positionStdEnu.allFinite() &&
                measurement.time >= 0 &&
                measurement.time < 604800 &&
                measurement.latitude >= - EIGEN_PI / 2 &&
                measurement.latitude <= EIGEN_PI /2 &&
                measurement.longitude >= - EIGEN_PI &&
                measurement.longitude <= EIGEN_PI &&
                (measurement.positionStdEnu.array() > 0).all()
            )
                return true;
            else
                return false;
        }
        else    //存在多余字段
            return false;
    }
    else
        return false;
}


}

namespace inertial_fusion::io
{
// 打开文件，不读取
[[nodiscard]] bool GnssReader::open(const std::string& filePath)
{
    // 预处理
        // 关闭上一文件
        inputFile_.close();
        // 清理输入流状态
        inputFile_.clear();
        // 清空历史错误信息
        lastError_ = "";
        // 重置previousTime_
        previousTime_.reset();

    // 打开新文件，返回打开结果
    inputFile_.open(filePath);

    if(inputFile_.is_open())
        return true;
    else
    {
        lastError_ = "文件打开失败";
        return false;
    }
}

// 读取下一条GNSS测量
[[nodiscard]] GnssReadStatus GnssReader::readNextMeasurement(
        GnssMeasurement& measurement)
{
    // 初始化读取行
    std::string line;

    // 局部变量用来存放解析数据
    GnssMeasurement candidate {};

    // 读取下一行
    if(std::getline(inputFile_, line))
    {
        // 读取成功，解析七个字段
        if(parseRecord(line, candidate))
        {
            // 解析成功
                // 存在上一时间戳，说明不是第一行
                if(previousTime_.has_value())
                {
                    // 时间严格递增，更新后返回：已读取
                    if(candidate.time > *previousTime_)
                    {
                        measurement = candidate;
                        previousTime_ = measurement.time;
                        return GnssReadStatus::MeasurementRead;
                    }
                    // 时间出现重复或者后退， 返回Error
                    else
                    {
                        lastError_ = "Current time is invalid";
                        return GnssReadStatus::Error;
                    }
                }
                // 不存在上一时间戳，说明读取的是第一行，更新后返回：已读取
                else
                {
                    measurement = candidate;
                    previousTime_ = measurement.time;
                    return GnssReadStatus::MeasurementRead;
                }
        }
        // 解析失败， 返回Error
        else
        {

            lastError_ = "Failed to parse line";
            return GnssReadStatus::Error;
        }
    }
    // 读取失败
    else
    {
        // 读取发生错误
        if(inputFile_.bad())
        {
            lastError_ = "Failed to read line";
            return GnssReadStatus::Error;
        }
        // 读到EOF
        else if(inputFile_.eof())
        {
            return GnssReadStatus::EndOfFile;
        }
        // 读到其他错误
        else
        {
            lastError_ = "Failed to read line";
            return GnssReadStatus::Error;
        }
    }
}

// 解析原始字段
[[nodiscard]] bool  GnssReader::parseRecord(
        const std::string& line,
        GnssMeasurement& measurement
    ) const
{
    // 将字符串转换为输入流
    std::istringstream iss{line};

    // 调用函数提取
    return extractRawData(iss, measurement);
}







}
