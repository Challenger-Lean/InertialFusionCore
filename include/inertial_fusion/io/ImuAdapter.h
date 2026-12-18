#ifndef IMU_ADAPTER_H
#define IMU_ADAPTER_H
#include "RawImuRecord.h"
#include "inertial_fusion/types/ImuSample.h"

namespace inertial_fusion::io
{
// 对原始IMU数据进行单位和坐标系转换
ImuSample adaptImuRecord(
    const RawImuRecord& current,
    double previousTime
);

}
#endif
