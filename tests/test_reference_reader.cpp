#include "framework/TestRunner.h"
#include "inertial_fusion/io/ReferenceReader.h"
#include "inertial_fusion/math/Quaternion.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace
{
using inertial_fusion::ReferenceState;
using inertial_fusion::io::ReferenceReader;
using S = inertial_fusion::io::ReferenceReadStatus;
using inertial_fusion::testing::TestRunner;

namespace fs = std::filesystem;

constexpr double pi = EIGEN_PI;

// ========================================
// 真实参考轨迹第一条记录验证
// ========================================

void checkFirst(
    TestRunner& t,
    const ReferenceState& s)
{
    t.expectTrue("first week", s.week == 0);

    t.expectNear(
        "first time",
        s.time,
        357473.0071,
        1e-9
    );

    t.expectNear(
        "first lat",
        s.latitude,
        0.531634792265,
        1e-10
    );

    t.expectNear(
        "first lon",
        s.longitude,
        1.997922094270,
        1e-10
    );

    t.expectNear(
        "first height",
        s.height,
        23.08001
    );

    t.expectVectorNear(
        "first velocity",
        s.velocityEnu,
        Eigen::Vector3d{-0.01352, 0.00257, -0.00570}
    );

    t.expectNear(
        "first norm",
        s.qbn.norm(),
        1.0
    );

    Eigen::Matrix3d R;

    R << 0.0781779261525, -0.996939310638, 0.000471981793153,
         0.996487384046, 0.0781567247569, 0.0300735733375,
        -0.0300184160227, -0.00188076569315, 0.999547576366;

    t.expectMatrixNear(
        "first attitude",
        s.qbn.toRotationMatrix(),
        R,
        1e-10
    );
}

// ========================================
// 单元测试
// ========================================

void testFiles(
    TestRunner& t,
    const std::string& path)
{
    ReferenceReader r;
    ReferenceState s{};

    // 读取下一条记录
    auto read = [&]
    {
        return r.readNextState(s);
    };

    // 写入测试数据并打开文件
    auto load = [&](const std::string& text)
    {
        std::ofstream out(path);

        out << text;
        out.close();

        if (!out || !r.open(path))
        {
            throw std::runtime_error(
                "Cannot load " + path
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
    // 水平朝北与水平朝东
    // ========================================

    load(
        "0 100 30 120 50 1 2 3 0 0 0\n"
        "0 200 45 90 100 3 -4 5 0 0 90"
    );

    // 水平朝北
    t.expectTrue(
        "north read",
        read() == S::StateRead
    );

    t.expectTrue("north week", s.week == 0);
    t.expectNear("north time", s.time, 100);
    t.expectNear("north lat", s.latitude, pi / 6);
    t.expectNear("north lon", s.longitude, 2 * pi / 3);
    t.expectNear("north height", s.height, 50);

    t.expectVectorNear(
        "north velocity",
        s.velocityEnu,
        Eigen::Vector3d{2, 1, -3}
    );

    t.expectTrue(
        "north attitude",
        inertial_fusion::math::isSameRotation(
            s.qbn,
            Eigen::Quaterniond::Identity()
        )
    );

    // 水平朝东
    t.expectTrue(
        "east read",
        read() == S::StateRead
    );

    t.expectTrue("east week", s.week == 0);
    t.expectNear("east time", s.time, 200);
    t.expectNear("east lat", s.latitude, pi / 4);
    t.expectNear("east lon", s.longitude, pi / 2);
    t.expectNear("east height", s.height, 100);

    t.expectVectorNear(
        "east velocity",
        s.velocityEnu,
        Eigen::Vector3d{-4, 3, -5}
    );

    Eigen::Matrix3d east;

    east << 0, 1, 0,
           -1, 0, 0,
            0, 0, 1;

    t.expectMatrixNear(
        "east attitude",
        s.qbn.toRotationMatrix(),
        east
    );

    t.expectTrue(
        "EOF",
        read() == S::EndOfFile
    );

    // ========================================
    // 真实参考轨迹样本
    // ========================================

    load(
        "0 357473.0071 30.4604298391 114.4725037978 23.08001 "
        "0.00257 -0.01352 0.00570 1.72019 -0.10776 274.48263"
    );

    t.expectTrue(
        "real sample",
        read() == S::StateRead
    );

    checkFirst(t, s);

    // ========================================
    // 非法输入与输出保护
    // ========================================

    auto reject = [&](const std::string& name,
                      const std::string& row)
    {
        load("0 10 30 120 50 1 2 3 0 0 90\n" + row);

        if (read() != S::StateRead)
        {
            throw std::runtime_error(
                name + " baseline"
            );
        }

        const auto old = s;

        // 非法记录必须返回 Error
        t.expectTrue(
            name + " error",
            read() == S::Error &&
            !r.lastError().empty()
        );

        // 读取失败不应修改原输出
        t.expectTrue(
            name + " unchanged",
            s.week == old.week &&
            s.time == old.time &&
            s.latitude == old.latitude &&
            s.longitude == old.longitude &&
            s.height == old.height &&
            s.velocityEnu == old.velocityEnu &&
            s.qbn.coeffs() == old.qbn.coeffs()
        );
    };

    reject(
        "short",
        "0 11 30"
    );

    reject(
        "extra",
        "0 11 0 0 0 0 0 0 0 0 0 extra"
    );

    reject(
        "week",
        "-1 11 0 0 0 0 0 0 0 0 0"
    );

    reject(
        "time",
        "0 604800 0 0 0 0 0 0 0 0 0"
    );

    reject(
        "duplicate",
        "0 10 0 0 0 0 0 0 0 0 0"
    );

    reject(
        "backwards",
        "0 9 0 0 0 0 0 0 0 0 0"
    );

    reject(
        "latitude",
        "0 11 91 0 0 0 0 0 0 0 0"
    );

    reject(
        "longitude",
        "0 11 0 -181 0 0 0 0 0 0 0"
    );

    reject(
        "velocity",
        "0 11 0 0 0 nan 0 0 0 0 0"
    );

    reject(
        "attitude",
        "0 11 0 0 0 0 0 0 0 0 inf"
    );

    // ========================================
    // 文件复用与非均匀采样
    // ========================================

    load(
        "0 0 0 0 0 0 0 0 0 0 0\n"
        "0 .002 0 0 0 0 0 0 0 0 0\n"
        "0 .0071 0 0 0 0 0 0 0 0 0"
    );

    t.expectTrue(
        "reset",
        r.lastError().empty()
    );

    t.expectTrue(
        "zero",
        read() == S::StateRead &&
        s.time == 0
    );

    t.expectTrue(
        "2 ms",
        read() == S::StateRead &&
        s.time == .002
    );

    t.expectTrue(
        "5.1 ms",
        read() == S::StateRead &&
        s.time == .0071
    );
}

// ========================================
// 真实参考轨迹全量验收
// ========================================

void testTruth(
    TestRunner& t,
    const std::string& path)
{
    ReferenceReader r;

    if (!r.open(path))
    {
        throw std::runtime_error(
            path + " " + r.lastError()
        );
    }

    ReferenceState s{};

    int count = 0;
    int shorts = 0;

    double prev = 0;
    double minDt = 1;
    double maxDt = 0;
    double maxErr = 0;

    // 遍历全部参考轨迹记录
    for (;;)
    {
        const auto status = r.readNextState(s);

        if (status == S::EndOfFile)
            break;

        // 四元数模长误差
        const double err =
            std::abs(s.qbn.norm() - 1);

        // 检查每一条测量的有效性
        if (
            status != S::StateRead ||
            s.week < 0 ||
            !(s.time >= 0 && s.time < 604800) ||
            (count && s.time <= prev) ||
            !(std::abs(s.latitude) <= pi / 2 &&
              std::abs(s.longitude) <= pi) ||
            !std::isfinite(s.height) ||
            !s.velocityEnu.allFinite() ||
            !(err <= 1e-12)
        )
        {
            throw std::runtime_error(
                "Invalid row " +
                std::to_string(count + 1) +
                " " +
                r.lastError()
            );
        }

        // 检查第一条真实记录
        if (count == 0)
        {
            checkFirst(t, s);
        }
        else
        {
            const double dt = s.time - prev;

            minDt = std::min(minDt, dt);
            maxDt = std::max(maxDt, dt);

            // 与 Python 脚本的短间隔阈值一致
            if (dt < 0.0025)
                ++shorts;
        }

        maxErr = std::max(maxErr, err);

        prev = s.time;
        ++count;
    }

    // 输出统计结果
    std::cout
        << std::fixed
        << std::setprecision(9)
        << "REF count=" << count
        << " last=" << prev
        << " minDt=" << minDt
        << " maxDt=" << maxDt
        << " short=" << shorts
        << " maxNormError="
        << std::scientific
        << maxErr
        << '\n';

    // 与 Python 数据分析结果交叉验证
    t.expectTrue(
        "count",
        count == 325012
    );

    t.expectNear(
        "end time",
        prev,
        359089.9880,
        1e-9
    );

    t.expectNear(
        "min dt",
        minDt,
        0.002,
        1e-9
    );

    t.expectNear(
        "max dt",
        maxDt,
        0.0051,
        1e-9
    );

    t.expectTrue(
        "short intervals",
        shorts == 1443
    );

    // 检查最后一条记录速度
    t.expectVectorNear(
        "last velocity",
        s.velocityEnu,
        Eigen::Vector3d{
            -4.93972,
            -3.49886,
             0.08077
        }
    );
}

}

// ========================================
// 测试入口
// ========================================

int main(int argc, char** argv)
{
    TestRunner t{"ReferenceReader"};

    try
    {
        // 无参数：单元测试
        if (argc == 1)
        {
            char dir[] = "/tmp/reference_reader_XXXXXX";

            if (!mkdtemp(dir))
            {
                throw std::runtime_error(
                    "Cannot create temp dir"
                );
            }

            const auto file =
                fs::path(dir) / "test.nav";

            testFiles(t, file.string());

            fs::remove(file);
            fs::remove(dir);
        }

        // 有文件路径参数：真实数据全量测试
        else if (argc == 2)
        {
            testTruth(t, argv[1]);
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
