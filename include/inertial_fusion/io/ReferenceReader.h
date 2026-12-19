#ifndef REFERENCE_READER_H
#define REFERENCE_READER_H
#include <fstream>
#include <string>
#include <optional>
#include "inertial_fusion/types/ReferenceState.h"
namespace inertial_fusion::io
{

// 读取状态
enum class ReferenceReadStatus
{
    StateRead,
    EndOfFile,
    Error
};

class ReferenceReader
{
public:
    // 打开文件
    [[nodiscard]] bool open(const std::string& filePath);

    // 读取下一条参考状态
    [[nodiscard]] ReferenceReadStatus readNextState(ReferenceState& state);

    // 返回错误信息
    [[nodiscard]] const std::string& lastError() const {return lastError_;}

private:
    std::ifstream inputFile_;

    std::optional<double> previousTime_;

    std::string lastError_;

    // 解析原始记录
    [[nodiscard]] bool parseRecord(
        const std::string& line,
        ReferenceState& state
    ) const;
};

}
#endif
