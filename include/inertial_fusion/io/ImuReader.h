#ifndef IMU_READER_H
#define IMU_READER_H
#include <fstream>
#include <string>
#include "inertial_fusion/types/ImuSample.h"
#include "inertial_fusion/io/RawImuRecord.h"

namespace inertial_fusion::io
{

// 读取状态
enum class ImuReadStatus
{
    SampleRead,
    EndOfFile,
    Error
};

class ImuReader
{
public:
    // 打开文件，保存第一条记录的时间戳
    [[nodiscard]] bool open(const std::string& filePath);

    // 读取下一条测量记录
    [[nodiscard]] ImuReadStatus readNextSample(ImuSample& sample);

    // 获取错误信息
    [[nodiscard]] const std::string& lastError() const {return lastError_;}

private:
    // 文件输入流
    std::ifstream inputFile_;

    // 上一采样时刻
    double previousTime_ {};

    // 最近一次错误信息
    std::string lastError_;

    // 解析一行原始记录
    [[nodiscard]] bool parseRecord(
        const std::string& line,
        RawImuRecord& record
    ) const;
};
}
#endif
