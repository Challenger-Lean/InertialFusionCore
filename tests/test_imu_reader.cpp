#include "framework/TestRunner.h"
#include "inertial_fusion/io/ImuReader.h"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <unistd.h>

namespace
{
using inertial_fusion::ImuSample;
using inertial_fusion::testing::TestRunner;
using namespace inertial_fusion::io;

namespace fs = std::filesystem;

// ========================================
// 文件读取与异常处理测试
// ========================================

void testFiles(TestRunner& t, const fs::path& dir)
{
    ImuReader r;
    ImuSample s{};

    const auto path = (dir / "imu.txt").string();

    const std::string first =
        "100.000 0 0 0 0 0 0\n";

    // 创建测试文件并重新打开
    auto openText = [&](const std::string& text)
    {
        std::ofstream out(path);

        out << text;
        out.close();

        if (!out)
            throw std::runtime_error("Cannot write fixture");

        return r.open(path);
    };

    // 文件不存在
    t.expectFalse(
        "missing file",
        r.open(path)
    );

    // 空文件
    t.expectFalse(
        "empty file",
        openText("")
    );

    // 首行字段不足
    t.expectFalse(
        "short first row",
        openText("100")
    );

    // 首行存在多余字段
    t.expectFalse(
        "extra first field",
        openText("100 0 0 0 0 0 0 8")
    );

    // 检查错误信息
    t.expectTrue(
        "first row error",
        !r.lastError().empty()
    );

    // 后续非法记录测试
    auto badRow = [&](const std::string& name,
                      const std::string& row)
    {
        t.expectTrue(
            name + " open",
            openText(first + row)
        );

        t.expectTrue(
            name + " status",
            r.readNextSample(s) == ImuReadStatus::Error
        );

        t.expectTrue(
            name + " message",
            !r.lastError().empty()
        );
    };

    // 字段不足
    badRow(
        "short",
        "100.005 0.001 -0.002"
    );

    // 字段过多
    badRow(
        "extra",
        "100.005 0 0 0 0 0 0 extra"
    );

    // 重复时间戳
    badRow(
        "duplicate",
        "100 0 0 0 0 0 0"
    );

    // 倒序时间戳
    badRow(
        "backwards",
        "99 0 0 0 0 0 0"
    );

    // ========================================
    // 正常连续读取与文件复用
    // ========================================

    const bool ok = openText(
        first +
        "100.005 0.001 -0.002 0.003 0.005 -0.010 -0.04905\n"
        "100.015 0.002 -0.004 0.006 0.010 -0.020 -0.09810"
    );

    t.expectTrue("reopen", ok);

    if (!ok)
        return;

    t.expectTrue(
        "error cleared",
        r.lastError().empty()
    );

    // 检查连续读取的测量结果
    auto check = [&](const std::string& name,
                     double time,
                     double dt)
    {
        const auto status = r.readNextSample(s);

        t.expectTrue(
            name + " read",
            status == ImuReadStatus::SampleRead
        );

        if (status != ImuReadStatus::SampleRead)
            return;

        t.expectNear(
            name + " time",
            s.time,
            time
        );

        t.expectNear(
            name + " dt",
            s.dt,
            dt
        );

        t.expectVectorNear(
            name + " omega",
            s.angularVelocity,
            Eigen::Vector3d{-0.4, 0.2, -0.6},
            1e-9
        );

        t.expectVectorNear(
            name + " force",
            s.specificForce,
            Eigen::Vector3d{-2, 1, 9.81},
            1e-9
        );
    };

    check("first", 100.005, 0.005);
    check("second", 100.015, 0.010);

    // 文件正常结束
    t.expectTrue(
        "EOF",
        r.readNextSample(s) == ImuReadStatus::EndOfFile
    );
}

// ========================================
// ADIS16465 真实数据全量测试
// ========================================

void testAdis(
    TestRunner& t,
    const std::string& path)
{
    ImuReader r;

    if (!r.open(path))
    {
        throw std::runtime_error(
            r.lastError() + " " + path
        );
    }

    ImuSample s{};

    std::size_t count{};

    double prev = 357473.004081971;
    double minDt = 1.0;
    double maxDt = 0.0;

    // 逐条读取全部 IMU 测量记录
    while (true)
    {
        const auto status = r.readNextSample(s);

        if (status == ImuReadStatus::EndOfFile)
            break;

        // 检查每一条输出记录的有效性
        if (
            status != ImuReadStatus::SampleRead ||
            !std::isfinite(s.time) ||
            !std::isfinite(s.dt) ||
            s.time <= prev ||
            s.dt <= 0 ||
            std::abs(s.time - prev - s.dt) > 1e-10 ||
            !s.angularVelocity.allFinite() ||
            !s.specificForce.allFinite()
        )
        {
            throw std::runtime_error(
                "Invalid row " +
                std::to_string(count + 2) +
                " " +
                r.lastError()
            );
        }

        // 验证第一条实际输出
        if (count == 0)
        {
            t.expectNear(
                "first time",
                s.time,
                357473.009065937,
                1e-9
            );

            t.expectNear(
                "first dt",
                s.dt,
                0.004983966,
                1e-10
            );

            t.expectVectorNear(
                "first RFU omega",
                s.angularVelocity,
                Eigen::Vector3d{
                    -0.01320013,
                     0.00381824,
                    -0.00087280
                },
                1e-7
            );

            t.expectVectorNear(
                "first RFU force",
                s.specificForce,
                Eigen::Vector3d{
                    -0.43368795,
                    -0.88207724,
                     9.94052145
                },
                2e-7
            );
        }

        // 更新统计信息
        ++count;

        prev = s.time;

        minDt = std::min(minDt, s.dt);
        maxDt = std::max(maxDt, s.dt);
    }

    // 输出全量统计结果
    std::cout << std::fixed
              << std::setprecision(9)
              << "ADIS samples=" << count
              << " last=" << prev
              << " dt(s)=" << minDt
              << " ... " << maxDt
              << '\n';

    // 与 Python 数据分析结果进行交叉验证
    t.expectTrue(
        "sample count",
        count == 324221
    );

    t.expectNear(
        "last time",
        prev,
        359089.998792010,
        1e-9
    );

    t.expectNear(
        "min dt",
        minDt,
        0.004964962,
        1e-9
    );

    t.expectNear(
        "max dt",
        maxDt,
        0.005007958,
        1e-9
    );
}

}

// ========================================
// 测试入口
// ========================================

int main(int argc, char** argv)
{
    TestRunner t{"ImuReader"};

    try
    {
        // 无参数：单元测试
        if (argc == 1)
        {
            const auto dir =
                fs::temp_directory_path() /
                ("imu_reader_" + std::to_string(getpid()));

            if (!fs::create_directory(dir))
                return 1;

            testFiles(t, dir);

            fs::remove(dir / "imu.txt");
            fs::remove(dir);
        }

        // 有文件路径参数：真实数据测试
        else if (argc == 2)
        {
            testAdis(t, argv[1]);
        }

        else
        {
            return 1;
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }

    return t.summary();
}
