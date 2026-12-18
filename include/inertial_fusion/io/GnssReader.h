#ifndef GNSS_READER_H
#define GNSS_READER_H
#include <optional>
#include <fstream>
#include <string>
#include "inertial_fusion/types/GnssMeasurement.h"
namespace inertial_fusion::io
{

// GNSS 文件读取状态
enum class GnssReadStatus
{
    MeasurementRead,
    EndOfFile,
    Error
};

class GnssReader
{
public:
    // 打开文件，不读取
    [[nodiscard]] bool open(const std::string& filePath);

    // 读取下一条GNSS测量
    [[nodiscard]] GnssReadStatus readNextMeasurement(GnssMeasurement& measurement);

    // 查询错误信息
    [[nodiscard]] const std::string& lastError() const {return lastError_;}

private:
    // 文件输入流
    std::ifstream inputFile_;

    // 上一次成功读取的时间
    std::optional<double> previousTime_;

    // 最近一次错误信息
    std::string lastError_;

    // 解析原始字段
    [[nodiscard]] bool parseRecord(
        const std::string& line,
        GnssMeasurement& measurement
    ) const;
};


}

#endif
