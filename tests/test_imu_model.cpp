#include "framework/TestRunner.h"

#include "inertial_fusion/imu/ImuModel.h"
#include "inertial_fusion/math/Rotation.h"
#include "inertial_fusion/math/Quaternion.h"
#include "inertial_fusion/io/ImuReader.h"
#include "inertial_fusion/io/ReferenceReader.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{

using namespace inertial_fusion::imu;
using namespace inertial_fusion::math;
using namespace inertial_fusion::io;

using inertial_fusion::ImuBias;
using inertial_fusion::ImuSample;
using inertial_fusion::ReferenceState;
using inertial_fusion::testing::TestRunner;


// ============================================================
// 1. 陀螺仪零偏与加速度计零偏补偿
// ============================================================

void testTwoTypesBias(TestRunner& test)
{
    // 构造包含零偏的原始 IMU 测量数据
    ImuSample sample{
        100.0,
        0.005,
        Eigen::Vector3d{0.11, -0.22, 0.33},
        Eigen::Vector3d{1.1, 2.2, 9.51}
    };

    // 构造已知零偏
    ImuBias bias{
        Eigen::Vector3d{0.01, -0.02, 0.03},
        Eigen::Vector3d{0.1, 0.2, -0.3}
    };

    // 执行零偏补偿
    ImuSample compensated = compensateImuBias(sample, bias);

    // 检查时间戳是否保持不变
    test.expectNear(
        "time",
        compensated.time,
        100.0
    );

    // 检查采样时间间隔是否保持不变
    test.expectNear(
        "dt",
        compensated.dt,
        0.005
    );

    // 检查陀螺仪零偏补偿结果
    test.expectVectorNear(
        "corrected angular velocity",
        compensated.angularVelocity,
        Eigen::Vector3d{0.1, -0.2, 0.3}
    );

    // 检查加速度计零偏补偿结果
    test.expectVectorNear(
        "corrected specific force",
        compensated.specificForce,
        Eigen::Vector3d{1.0, 2.0, 9.81}
    );

    // 检查原始角速度是否被修改
    test.expectVectorNear(
        "original angular velocity unchanged",
        sample.angularVelocity,
        Eigen::Vector3d{0.11, -0.22, 0.33}
    );

    // 检查原始比力是否被修改
    test.expectVectorNear(
        "original specific force unchanged",
        sample.specificForce,
        Eigen::Vector3d{1.1, 2.2, 9.51}
    );
}


// ============================================================
// 2. 零偏为零
// ============================================================

void testZeroBias(TestRunner& test)
{
    ImuSample sample{
        100.0,
        0.005,
        Eigen::Vector3d{0.11, -0.22, 0.33},
        Eigen::Vector3d{1.1, 2.2, 9.51}
    };

    // 默认构造的两种零偏均为零
    ImuBias bias{};

    ImuSample compensated = compensateImuBias(sample, bias);

    // 零偏为零时，补偿前后的测量值应该完全一致
    test.expectVectorNear(
        "zero gyro bias",
        compensated.angularVelocity,
        sample.angularVelocity
    );

    test.expectVectorNear(
        "zero accel bias",
        compensated.specificForce,
        sample.specificForce
    );
}


// ============================================================
// 3. 水平静止
// ============================================================

void testHorizontallyStationary(TestRunner& test)
{
    // 车辆水平静止，车头朝北
    // 此时 RFU 与 ENU 重合
    Eigen::Quaterniond qbn = Eigen::Quaterniond::Identity();

    // 静止情况下，加速度计测得向上的比力
    Eigen::Vector3d fb{0.0, 0.0, 9.81};

    // 恢复出的运动加速度应该为零
    Eigen::Vector3d expectedAcceleration = Eigen::Vector3d::Zero();

    test.expectVectorNear(
        "horizontal stationary",
        computeNavigationAcceleration(qbn, fb),
        expectedAcceleration,
        1e-10
    );
}


// ============================================================
// 4. 车辆朝东加速
// ============================================================

void testAcceleratingEast(TestRunner& test)
{
    // 车辆水平放置，车头朝东，航向角为 90 度
    Eigen::Matrix3d rotationMatrix =
        headingToRotation(EIGEN_PI / 2.0);

    Eigen::Quaterniond qbn =
        rotationMatrixToQuaternion(rotationMatrix);

    // RFU 坐标系下，Y 轴为车辆前进方向
    // 车辆向前加速 2 m/s²
    Eigen::Vector3d fb{0.0, 2.0, 9.81};

    // 在 ENU 坐标系中，车辆向东加速
    Eigen::Vector3d expectedAcceleration{2.0, 0.0, 0.0};

    test.expectVectorNear(
        "accelerating east",
        computeNavigationAcceleration(qbn, fb),
        expectedAcceleration
    );
}


// ============================================================
// 5. 倾斜静止
// ============================================================

void testTiltedStationary(TestRunner& test)
{
    // IMU 绕 X 轴正方向旋转 30 度
    constexpr double angle = EIGEN_PI / 6.0;

    Eigen::Quaterniond qbn{
        Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitX())
    };

    // 静止状态下，导航系比力仍然竖直向上
    //
    // 将其转换至倾斜后的机体系
    //
    // fx = 0
    // fy = g * sin(30°)
    // fz = g * cos(30°)
    //
    // 使用独立计算的结果验证旋转方向是否正确
    Eigen::Vector3d fb{
        0.0,
        4.905,
        4.905 * std::sqrt(3.0)
    };

    // 尽管 IMU 存在倾斜，但它仍然处于静止状态
    // 正确恢复姿态并补偿重力后，运动加速度应为零
    Eigen::Vector3d expectedAcceleration = Eigen::Vector3d::Zero();

    test.expectVectorNear(
        "tilted stationary",
        computeNavigationAcceleration(qbn, fb),
        expectedAcceleration,
        1e-10
    );
}


// ============================================================
// 6. 自由落体
// ============================================================

void testFreeFall(TestRunner& test)
{
    // 自由落体时，理想加速度计测得的比力为零
    Eigen::Vector3d fb = Eigen::Vector3d::Zero();

    // 设置一个非水平姿态
    // 验证自由落体的运动加速度与 IMU 姿态无关
    Eigen::Quaterniond qbn{
        Eigen::AngleAxisd(
            EIGEN_PI / 6.0,
            Eigen::Vector3d::UnitX()
        )
    };

    // ENU 坐标系下，重力方向竖直向下
    Eigen::Vector3d expectedAcceleration{0.0, 0.0, -9.81};

    test.expectVectorNear(
        "free fall",
        computeNavigationAcceleration(qbn, fb),
        expectedAcceleration
    );
}


// ============================================================
// 7. 零偏补偿与运动加速度恢复联合测试
// ============================================================

void testBiasAndAcceleration(TestRunner& test)
{
    // 原始 IMU 数据
    ImuSample sample{
        100.0,
        0.005,
        Eigen::Vector3d{0.11, -0.22, 0.33},
        Eigen::Vector3d{1.1, 2.2, 9.51}
    };

    // 已知零偏
    ImuBias bias{
        Eigen::Vector3d{0.01, -0.02, 0.03},
        Eigen::Vector3d{0.1, 0.2, -0.3}
    };

    // 第一步：补偿零偏
    ImuSample compensated = compensateImuBias(sample, bias);

    // 第二步：设置水平朝北姿态
    Eigen::Quaterniond qbn = Eigen::Quaterniond::Identity();

    // 第三步：恢复导航系运动加速度
    Eigen::Vector3d acceleration =
        computeNavigationAcceleration(
            qbn,
            compensated.specificForce
        );

    // 补偿后的比力为 (1, 2, 9.81)
    // 恢复重力后应得到 (1, 2, 0)
    Eigen::Vector3d expectedAcceleration{1.0, 2.0, 0.0};

    test.expectVectorNear(
        "bias compensation and acceleration recovery",
        acceleration,
        expectedAcceleration
    );
}


// ============================================================
// 异常测试辅助函数
// ============================================================

// 检查指定操作是否抛出 std::invalid_argument
// 避免每个异常测试都重复编写 try-catch
template<typename Function>
void expectInvalidArgument(
    TestRunner& test,
    const std::string& name,
    Function operation
)
{
    bool exceptionCaught = false;

    try
    {
        operation();
    }
    catch(const std::invalid_argument&)
    {
        exceptionCaught = true;
    }

    test.expectTrue(name, exceptionCaught);
}


// ============================================================
// 8. IMU 零偏补偿非法输入
// ============================================================

void testInvalidImuInput(TestRunner& test)
{
    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const double infinity =
        std::numeric_limits<double>::infinity();

    // 合法的基础测试数据
    const ImuSample validSample{
        100.0,
        0.005,
        Eigen::Vector3d{0.1, 0.2, 0.3},
        Eigen::Vector3d{1.0, 2.0, 9.81}
    };

    const ImuBias validBias{};

    // 时间戳为 NaN
    expectInvalidArgument(test, "invalid time", [&]()
    {
        ImuSample sample = validSample;
        sample.time = nan;

        (void)compensateImuBias(sample, validBias);
    });

    // 采样时间间隔为零
    expectInvalidArgument(test, "zero dt", [&]()
    {
        ImuSample sample = validSample;
        sample.dt = 0.0;

        (void)compensateImuBias(sample, validBias);
    });

    // 采样时间间隔为负数
    expectInvalidArgument(test, "negative dt", [&]()
    {
        ImuSample sample = validSample;
        sample.dt = -0.005;

        (void)compensateImuBias(sample, validBias);
    });

    // 采样时间间隔为无穷大
    expectInvalidArgument(test, "infinite dt", [&]()
    {
        ImuSample sample = validSample;
        sample.dt = infinity;

        (void)compensateImuBias(sample, validBias);
    });

    // 角速度包含 NaN
    expectInvalidArgument(test, "invalid angular velocity", [&]()
    {
        ImuSample sample = validSample;
        sample.angularVelocity.x() = nan;

        (void)compensateImuBias(sample, validBias);
    });

    // 比力包含无穷大
    expectInvalidArgument(test, "invalid specific force", [&]()
    {
        ImuSample sample = validSample;
        sample.specificForce.y() = infinity;

        (void)compensateImuBias(sample, validBias);
    });

    // 陀螺仪零偏包含 NaN
    expectInvalidArgument(test, "invalid gyro bias", [&]()
    {
        ImuBias bias{};
        bias.gyroBias.z() = nan;

        (void)compensateImuBias(validSample, bias);
    });

    // 加速度计零偏包含无穷大
    expectInvalidArgument(test, "invalid accel bias", [&]()
    {
        ImuBias bias{};
        bias.accelBias.x() = infinity;

        (void)compensateImuBias(validSample, bias);
    });
}


// ============================================================
// 9. 运动加速度恢复非法输入
// ============================================================

void testInvalidAccelerationInput(TestRunner& test)
{
    const double nan =
        std::numeric_limits<double>::quiet_NaN();

    const Eigen::Quaterniond validQuaternion =
        Eigen::Quaterniond::Identity();

    const Eigen::Vector3d validForce{0.0, 0.0, 9.81};

    // 非单位四元数
    expectInvalidArgument(test, "non-unit quaternion", [&]()
    {
        Eigen::Quaterniond qbn{2.0, 0.0, 0.0, 0.0};

        (void)computeNavigationAcceleration(qbn, validForce);
    });

    // 四元数包含 NaN
    expectInvalidArgument(test, "invalid quaternion", [&]()
    {
        Eigen::Quaterniond qbn{nan, 0.0, 0.0, 0.0};

        (void)computeNavigationAcceleration(qbn, validForce);
    });

    // 补偿后的比力包含 NaN
    expectInvalidArgument(test, "invalid corrected force", [&]()
    {
        Eigen::Vector3d fb{0.0, nan, 0.0};

        (void)computeNavigationAcceleration(validQuaternion, fb);
    });
}


// ============================================================
// 10. ADIS16465 真实数据联合测试
// ============================================================

void testRealDataset(
    TestRunner& test,
    const std::string& imuPath,
    const std::string& referencePath
)
{
    // --------------------------------------------------------
    // 1. 打开 IMU 数据与参考轨迹文件
    // --------------------------------------------------------

    ImuReader imuReader;
    ReferenceReader referenceReader;

    if(!imuReader.open(imuPath))
        throw std::runtime_error(imuReader.lastError());

    if(!referenceReader.open(referencePath))
        throw std::runtime_error(referenceReader.lastError());


    // --------------------------------------------------------
    // 2. 设置测试时间窗口
    // --------------------------------------------------------

    // 此时间段位于此前发现的最长低速候选区间内部
    // 取中间 20 秒，减少车辆启停过程的影响
    constexpr double startTime = 357780.0;
    constexpr double endTime = 357800.0;


    // --------------------------------------------------------
    // 3. 初始化统计变量
    // --------------------------------------------------------

    int sampleCount = 0;

    Eigen::Vector3d angularVelocitySum =
        Eigen::Vector3d::Zero();

    Eigen::Vector3d accelerationSum =
        Eigen::Vector3d::Zero();

    // 用于计算运动加速度的均方根
    double accelerationSquaredSum = 0.0;

    // 最大参考速度
    double maxReferenceSpeed = 0.0;

    // IMU 时间戳与最近参考时间戳之间的最大差值
    double maxTimeDifference = 0.0;

    // 当前尚未估计真实零偏，暂时全部设为零
    ImuBias bias{};


    // --------------------------------------------------------
    // 4. 准备参考轨迹读取
    // --------------------------------------------------------

    // 保存 IMU 时间戳前后的两条参考状态
    ReferenceState previousReference{};
    ReferenceState currentReference{};

    // 读取下一条参考状态
    auto readNextReference = [&]()
    {
        ReferenceReadStatus status =
            referenceReader.readNextState(currentReference);

        if(status != ReferenceReadStatus::StateRead)
        {
            throw std::runtime_error(
                "Reference data ended early or failed: "
                + referenceReader.lastError()
            );
        }
    };

    // 读取第一条参考状态
    readNextReference();


    // --------------------------------------------------------
    // 5. 逐条读取 IMU 数据
    // --------------------------------------------------------

    ImuSample sample{};

    while(true)
    {
        ImuReadStatus status =
            imuReader.readNextSample(sample);

        // 在到达测试窗口结束时间之前，文件不应结束
        if(status != ImuReadStatus::SampleRead)
        {
            throw std::runtime_error(
                "IMU data ended early or failed: "
                + imuReader.lastError()
            );
        }

        // 跳过测试窗口之前的数据
        if(sample.time < startTime)
            continue;

        // 到达测试窗口结束时间
        if(sample.time >= endTime)
            break;


        // ----------------------------------------------------
        // 6. 按照时间戳匹配参考姿态
        // ----------------------------------------------------

        // 不断向后读取参考轨迹，直到满足
        //
        // previousReference.time <= sample.time
        // sample.time <= currentReference.time

        while(currentReference.time < sample.time)
        {
            previousReference = currentReference;
            readNextReference();
        }

        // 检查参考轨迹是否覆盖当前 IMU 时刻
        if(previousReference.time > sample.time ||
           previousReference.time < startTime - 0.01)
        {
            throw std::runtime_error(
                "Missing previous reference state"
            );
        }

        // 已知该数据集参考轨迹的最大采样间隔约为 5.1 ms
        double referenceInterval =
            currentReference.time - previousReference.time;

        if(referenceInterval > 0.005101)
        {
            throw std::runtime_error(
                "Unexpected reference time gap"
            );
        }

        // 分别计算 IMU 时刻与前后参考时刻的距离
        double previousDifference =
            sample.time - previousReference.time;

        double currentDifference =
            currentReference.time - sample.time;

        // 选择时间距离最近的参考状态
        const ReferenceState& nearestReference =
            (previousDifference <= currentDifference)
            ? previousReference
            : currentReference;

        // 更新最大时间匹配误差
        double timeDifference =
            std::abs(nearestReference.time - sample.time);

        maxTimeDifference = std::max(
            maxTimeDifference,
            timeDifference
        );

        // 更新最大参考速度
        double referenceSpeed =
            nearestReference.velocityEnu.norm();

        maxReferenceSpeed = std::max(
            maxReferenceSpeed,
            referenceSpeed
        );


        // ----------------------------------------------------
        // 7. 零偏补偿与运动加速度恢复
        // ----------------------------------------------------

        // 暂时使用零偏为零的测量模型
        ImuSample compensated =
            compensateImuBias(sample, bias);

        // 使用参考轨迹提供的 RFU -> ENU 姿态
        // 单独验证比力旋转和重力补偿是否正确
        Eigen::Vector3d acceleration =
            computeNavigationAcceleration(
                nearestReference.qbn,
                compensated.specificForce
            );


        // ----------------------------------------------------
        // 8. 累加统计量
        // ----------------------------------------------------

        angularVelocitySum += compensated.angularVelocity;

        accelerationSum += acceleration;

        accelerationSquaredSum += acceleration.squaredNorm();

        ++sampleCount;
    }


    // --------------------------------------------------------
    // 9. 检查样本数量
    // --------------------------------------------------------

    // 实际采样率约为 200.51 Hz
    // 20 秒内预计获得约 4010 条 IMU 数据
    test.expectTrue(
        "20 second sample count",
        sampleCount >= 3990 && sampleCount <= 4030
    );

    // 避免样本数量为零时发生除零
    if(sampleCount == 0)
        return;


    // --------------------------------------------------------
    // 10. 计算平均值与均方根
    // --------------------------------------------------------

    Eigen::Vector3d meanAngularVelocity =
        angularVelocitySum / sampleCount;

    Eigen::Vector3d meanAcceleration =
        accelerationSum / sampleCount;

    // RMS = sqrt(sum(||a_i||²) / N)
    double accelerationRms =
        std::sqrt(accelerationSquaredSum / sampleCount);


    // --------------------------------------------------------
    // 11. 输出真实数据统计结果
    // --------------------------------------------------------

    std::cout << "\n";
    std::cout << "========================================\n";
    std::cout << "       REAL IMU MODEL ANALYSIS\n";
    std::cout << "========================================\n";

    std::cout << "Sample count: "
              << sampleCount << "\n";

    std::cout << "Max time difference (ms): "
              << maxTimeDifference * 1000.0 << "\n";

    std::cout << "Max reference speed (m/s): "
              << maxReferenceSpeed << "\n";

    std::cout << "\nMean angular velocity RFU (rad/s):\n"
              << meanAngularVelocity.transpose() << "\n";

    std::cout << "\nMean acceleration ENU (m/s^2):\n"
              << meanAcceleration.transpose() << "\n";

    std::cout << "\nMean acceleration norm (m/s^2): "
              << meanAcceleration.norm() << "\n";

    std::cout << "Acceleration RMS (m/s^2): "
              << accelerationRms << "\n";

    std::cout << "========================================\n\n";


    // --------------------------------------------------------
    // 12. 真实数据验收
    // --------------------------------------------------------

    // 最近时间戳匹配的理论最大误差约为
    // 最大参考采样间隔的一半，即 2.55 ms
    test.expectTrue(
        "reference time alignment",
        maxTimeDifference <= 0.002551
    );

    // 确认所选区间处于低速状态
    test.expectTrue(
        "low reference speed",
        maxReferenceSpeed <= 0.1
    );

    // 检查统计结果是否全部有限
    test.expectTrue(
        "finite statistics",
        meanAngularVelocity.allFinite() &&
        meanAcceleration.allFinite() &&
        std::isfinite(accelerationRms)
    );

    // 初步检查重力补偿是否存在明显错误
    //
    // 此处采用较宽松的阈值，主要用于发现
    // 重力方向错误、坐标转换错误、姿态方向错误等问题
    //
    // 该阈值不作为 IMU 零偏精度的验收标准
    test.expectTrue(
        "gravity cancellation",
        meanAcceleration.norm() < 1.0
    );
}

}


// ============================================================
// 测试程序入口
// ============================================================

int main(int argc, char** argv)
{
    TestRunner test{"ImuModel"};

    try
    {
        // 无命令行参数，运行人工构造的单元测试
        if(argc == 1)
        {
            testTwoTypesBias(test);

            testZeroBias(test);

            testHorizontallyStationary(test);

            testAcceleratingEast(test);

            testTiltedStationary(test);

            testFreeFall(test);

            testBiasAndAcceleration(test);

            testInvalidImuInput(test);

            testInvalidAccelerationInput(test);
        }

        // 提供 IMU 和参考轨迹文件路径，运行真实数据测试
        else if(argc == 3)
        {
            testRealDataset(
                test,
                argv[1],
                argv[2]
            );
        }

        // 命令行参数数量错误
        else
        {
            std::cerr
                << "Usage: test_imu_model [IMU_FILE REF_FILE]\n";

            return 2;
        }
    }
    catch(const std::exception& exception)
    {
        std::cerr << "[ERROR] "
                  << exception.what()
                  << "\n";

        return 1;
    }

    return test.summary();
}
