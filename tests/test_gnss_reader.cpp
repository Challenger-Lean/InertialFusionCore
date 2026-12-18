#include "framework/TestRunner.h"
#include "inertial_fusion/io/GnssReader.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

namespace
{
using inertial_fusion::GnssMeasurement;
using inertial_fusion::testing::TestRunner;
using inertial_fusion::io::GnssReader;
using S = inertial_fusion::io::GnssReadStatus;

namespace fs = std::filesystem;

constexpr double pi = EIGEN_PI;

// ========================================
// 文件读取与异常处理测试
// ========================================

void testFiles(TestRunner& t, const std::string& path)
{
    GnssReader r;
    GnssMeasurement m{};

    // 读取下一条测量
    auto read = [&]
    {
        return r.readNextMeasurement(m);
    };

    // 创建测试文件并重新打开
    auto load = [&](const std::string& text)
    {
        std::ofstream out(path);

        out << text;
        out.close();

        if (!out || !r.open(path))
        {
            throw std::runtime_error(
                "Fixture setup failed: " + path
            );
        }
    };

    // 文件不存在
    t.expectFalse("missing file", r.open(path));

    // 空文件
    load("");

    t.expectTrue(
        "empty file",
        read() == S::EndOfFile
    );

    // ========================================
    // 正常测量与单位转换
    // ========================================

    // 首帧为零秒，第二行无末尾换行
    load(
        "0 30 120 50 0.01 0.02 0.03\n"
        "1 -45 -90 -10 0.04 0.05 0.06"
    );

    // 第一条记录
    t.expectTrue(
        "first read",
        read() == S::MeasurementRead
    );

    t.expectNear(
        "first time",
        m.time,
        0
    );

    t.expectNear(
        "first lat",
        m.latitude,
        pi / 6
    );

    t.expectNear(
        "first lon",
        m.longitude,
        2 * pi / 3
    );

    t.expectNear(
        "first height",
        m.height,
        50
    );

    t.expectVectorNear(
        "first ENU",
        m.positionStdEnu,
        Eigen::Vector3d{0.02, 0.01, 0.03}
    );

    // 第二条记录
    t.expectTrue(
        "second read",
        read() == S::MeasurementRead
    );

    t.expectNear(
        "second time",
        m.time,
        1
    );

    t.expectNear(
        "second lat",
        m.latitude,
        -pi / 4
    );

    t.expectNear(
        "second lon",
        m.longitude,
        -pi / 2
    );

    t.expectNear(
        "second height",
        m.height,
        -10
    );

    t.expectVectorNear(
        "second ENU",
        m.positionStdEnu,
        Eigen::Vector3d{0.05, 0.04, 0.06}
    );

    t.expectTrue(
        "normal EOF",
        read() == S::EndOfFile
    );

    // ========================================
    // GNSS 缺失历元测试
    // ========================================

    load(
        "358684 30 120 50 .01 .02 .03\n"
        "358686 31 121 51 .02 .03 .04"
    );

    t.expectTrue(
        "before gap",
        read() == S::MeasurementRead &&
        m.time == 358684
    );

    const double before = m.time;

    t.expectTrue(
        "after gap",
        read() == S::MeasurementRead &&
        m.time == 358686
    );

    t.expectNear(
        "gap seconds",
        m.time - before,
        2
    );

    t.expectTrue(
        "gap EOF",
        read() == S::EndOfFile
    );

    // ========================================
    // 非法数据与输出保护测试
    // ========================================

    auto reject = [&](const std::string& name,
                      const std::string& row)
    {
        load("10 30 120 50 1 2 3\n" + row);

        // 先读取一条正常测量
        if (read() != S::MeasurementRead)
        {
            throw std::runtime_error(
                name + " baseline failed"
            );
        }

        const auto old = m;

        // 检查非法记录是否被拒绝
        t.expectTrue(
            name + " error",
            read() == S::Error &&
            !r.lastError().empty()
        );

        // 检查读取失败后原输出是否保持不变
        t.expectTrue(
            name + " unchanged",
            m.time == old.time &&
            m.latitude == old.latitude &&
            m.longitude == old.longitude &&
            m.height == old.height &&
            m.positionStdEnu == old.positionStdEnu
        );
    };

    // 字段不足
    reject("short", "11 45");

    // 字段过多
    reject("extra", "11 0 0 0 1 2 3 extra");

    // 重复时间戳
    reject("duplicate", "10 0 0 0 1 2 3");

    // 倒序时间戳
    reject("backwards", "9 0 0 0 1 2 3");

    // 非法周内秒
    reject("week end", "604800 0 0 0 1 2 3");

    // 非法纬度
    reject("latitude", "11 91 0 0 1 2 3");

    // 非法经度
    reject("longitude", "11 0 -181 0 1 2 3");

    // 标准差为零
    reject("zero std", "11 0 0 0 1 0 3");

    // 标准差为负
    reject("negative std", "11 0 0 0 1 2 -3");

    // 非有限输入
    reject("nonfinite", "11 0 0 nan 1 2 3");

    // ========================================
    // 边界值与文件复用测试
    // ========================================

    load("-1 0 0 0 1 2 3");

    t.expectTrue(
        "negative first time",
        read() == S::Error
    );

    load(
        "0 -90 180 0 1 2 3\n"
        "604799.5 90 -180 0 1 2 3"
    );

    t.expectTrue(
        "error reset",
        r.lastError().empty()
    );

    t.expectTrue(
        "lower bound",
        read() == S::MeasurementRead &&
        m.time == 0
    );

    t.expectTrue(
        "upper bound",
        read() == S::MeasurementRead &&
        m.time == 604799.5
    );
}

// ========================================
// GNSS RTK 真实数据全量验收
// ========================================

void testRtk(
    TestRunner& t,
    const std::string& path)
{
    GnssReader r;

    if (!r.open(path))
    {
        throw std::runtime_error(
            path + " " + r.lastError()
        );
    }

    GnssMeasurement m{};

    int count = 0;

    double prev = 0;
    double maxDt = 0;

    // 遍历全部 GNSS 测量记录
    for (;;)
    {
        const auto status = r.readNextMeasurement(m);

        if (status == S::EndOfFile)
            break;

        // 该数据集从 357473 开始，缺失 358685
        const int expected =
            357473 + count +
            (count >= 358685 - 357473);

        // 检查时间戳与全部测量字段
        if (
            status != S::MeasurementRead ||
            m.time != expected ||
            !(std::abs(m.latitude) <= pi / 2 &&
              std::abs(m.longitude) <= pi) ||
            !std::isfinite(m.height) ||
            !m.positionStdEnu.allFinite() ||
            !(m.positionStdEnu.array() > 0).all()
        )
        {
            std::cerr
                << "Row " << count + 1
                << " expected " << expected
                << " actual " << m.time
                << " " << r.lastError()
                << '\n';

            throw std::runtime_error(
                "Invalid RTK record"
            );
        }

        // 第一条真实 GNSS 测量
        if (count == 0)
        {
            t.expectNear(
                "first lat",
                m.latitude,
                30.4604325443 * pi / 180
            );

            t.expectNear(
                "first lon",
                m.longitude,
                114.4725046685 * pi / 180
            );

            t.expectNear(
                "first height",
                m.height,
                23
            );

            t.expectVectorNear(
                "first ENU",
                m.positionStdEnu,
                Eigen::Vector3d{0.011, 0.008, 0.036}
            );
        }
        else
        {
            maxDt = std::max(
                maxDt,
                m.time - prev
            );
        }

        // 更新统计信息
        prev = m.time;
        ++count;
    }

    // 输出统计结果
    std::cout
        << "RTK count=" << count
        << " last=" << prev
        << " maxDt=" << maxDt
        << '\n';

    // 与 Python 数据检查结果交叉验证
    t.expectTrue(
        "grid excluding 358685",
        count == 1616
    );

    t.expectNear(
        "last time",
        prev,
        359089
    );

    t.expectNear(
        "max dt",
        maxDt,
        2
    );
}

}

// ========================================
// 测试入口
// ========================================

int main(int argc, char** argv)
{
    TestRunner t{"GnssReader"};

    try
    {
        // 无参数：单元测试
        if (argc == 1)
        {
            char dir[] = "/tmp/gnss_reader_XXXXXX";

            if (!mkdtemp(dir))
            {
                throw std::runtime_error(
                    "Cannot create temp dir"
                );
            }

            const auto path =
                fs::path(dir) / "test.pos";

            testFiles(t, path.string());

            fs::remove(path);
            fs::remove(dir);
        }

        // 有文件路径参数：真实数据测试
        else if (argc == 2)
        {
            testRtk(t, argv[1]);
        }

        else
        {
            return 1;
        }

        return t.summary();
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
