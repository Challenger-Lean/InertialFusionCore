#include "inertial_fusion/io/ImuReader.h"
#include "inertial_fusion/io/ImuAdapter.h"
#include <fstream>
#include <sstream>
#include <string>
#include <cmath>
#include <stdexcept>

namespace
{
using namespace inertial_fusion::io;

// 从输入流提取原始数据的函数
bool extractRawData(
    std::istringstream& iss,
    RawImuRecord& record)
{
    if(
        iss >> record.time
            >> record.deltaAngleFrd.x()
            >> record.deltaAngleFrd.y()
            >> record.deltaAngleFrd.z()
            >> record.deltaVelocityFrd.x()
            >> record.deltaVelocityFrd.y()
            >> record.deltaVelocityFrd.z()
    )
    {
        std::string extra;
        if(!(iss >> extra))
        {
            // 读取完成且不存在多余字段，检查数值有效性
            if(
                std::isfinite(record.time) &&
                record.deltaAngleFrd.allFinite() &&
                record.deltaVelocityFrd.allFinite()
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
// 打开文件，保存第一条记录的时间戳
[[nodiscard]] bool ImuReader::open(const std::string& filePath)
{
    // 关闭之前打开的文件并清理输入流状态
    inputFile_.close();
    inputFile_.clear();

    // 清理历史错误信息和事件记录
    lastError_ = "";
    previousTime_ = 0.0;

    // 打开文件
    inputFile_.open(filePath);

    // 判断是否打开成功
    if(!inputFile_.is_open())
    {
        lastError_ = "Failed to open file";
        return false;
    }

    // 初始化第一行
    std::string firstLine;
    // 初始化原始数据结构
    RawImuRecord record;

    // 读取第一行
    if(std::getline(inputFile_, firstLine))
    {
    // 调用函数解析第一行原始数据
        // 解析成功，保存时间未初始时间，返回True
        if(parseRecord(firstLine, record))
        {
            previousTime_ = record.time;
            return true;
        }
        // 解析失败记录错误，返回False;
        else
        {
            lastError_ = "Failed to parse first line";
            return false;
        }
    }
    else
    {
        // 读取失败返回错误
        lastError_ = "Failed to read first line";
        return false;
    }
}

// 解析一行原始数据
// 从第二行开始解析，因为第一行只需要提取时间作为初始时间
// ，不需要转换数据
[[nodiscard]] bool ImuReader::parseRecord(
        const std::string& line,
        RawImuRecord& record
) const
{
    // 将字符转转换为输入流
    std::istringstream iss{line};

    // 依次提取数据, 返回是否正确提取
    return extractRawData(iss, record);
}

// 读取下一条测量记录
[[nodiscard]] ImuReadStatus ImuReader::readNextSample(ImuSample& sample)
{
    // 初始化读取行
    std::string line;

    // 初始化原始数据结构
    RawImuRecord currentRecord;

    // 读取下一行
    if(std::getline(inputFile_, line))
    {
        // 读取成功，解析本行的原始数据
        if(parseRecord(line, currentRecord))
        {
        // 解析成功， 调用函数转换原始数据到内部标准数据结构
            // 转换成功， 更新previousTime_，返回SampleRead
            try
            {
                sample = adaptImuRecord(currentRecord, previousTime_);
                previousTime_ = currentRecord.time;
                return ImuReadStatus::SampleRead;
            }
            // 转换失败， 返回Error
            catch(const std::invalid_argument& e)
            {
                lastError_ = e.what();
                return ImuReadStatus::Error;
            }
        }
        // 解析失败， 返回Error
        else
        {
            lastError_ = "Failed to parse next line";
            return ImuReadStatus::Error;
        }
    }
    else
    {
    // 读取失败
        // 读取发生错误, 返回Error
        if(inputFile_.bad())
        {
            lastError_ = "Failed to read next line";
            return ImuReadStatus::Error;
        }
        // 到达文件结尾，返回EndOfFile
        else if(inputFile_.eof())
        {
            return ImuReadStatus::EndOfFile;
        }
        // 其他读取错误
        else
        {
            lastError_ = "Failed to read next line";
            return ImuReadStatus::Error;
        }
    }
}
}
