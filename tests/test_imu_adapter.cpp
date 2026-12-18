#include "framework/TestRunner.h"
#include "inertial_fusion/io/ImuAdapter.h"
#include "inertial_fusion/io/RawImuRecord.h"
#include "inertial_fusion/types/ImuSample.h"
#include <limits>
#include <stdexcept>

namespace
{
using inertial_fusion::testing::TestRunner;
using namespace inertial_fusion::io;

void testNormal(TestRunner& test)
{
    RawImuRecord current{
        0.005,
        Eigen::Vector3d{0.001,-0.002,0.003},
        Eigen::Vector3d{0.005,-0.01,-0.04905}
    };

    inertial_fusion::ImuSample sample = adaptImuRecord(current, 0.0);

    test.expectNear(
        "time",
        sample.time,
        0.005
    );
    test.expectNear(
        "dt",
        sample.dt,
        0.005
    );
    test.expectVectorNear(
        "angularVelocity",
        sample.angularVelocity,
        Eigen::Vector3d{-0.4,0.2,-0.6}
    );
    test.expectVectorNear(
        "specificForce",
        sample.specificForce,
        Eigen::Vector3d{-2,1,9.81}
    );
}

void testStatic(TestRunner& test)
{
    RawImuRecord current{
        0.01,
        Eigen::Vector3d{0.00,0.00,0.00},
        Eigen::Vector3d{0.00,0.0,-0.0981}
    };

    inertial_fusion::ImuSample sample = adaptImuRecord(current, 0.0);

    test.expectNear(
        "time",
        sample.time,
        0.01
    );
    test.expectNear(
        "dt",
        sample.dt,
        0.01
    );
    test.expectVectorNear(
        "angularVelocity",
        sample.angularVelocity,
        Eigen::Vector3d{0,0,0}
    );
    test.expectVectorNear(
        "specificForce",
        sample.specificForce,
        Eigen::Vector3d{0,0,9.81}
    );
}


void testDuplicateTimestamp(TestRunner& test)
{
    RawImuRecord current{
        100,
        Eigen::Vector3d{0.00,0.00,0.00},
        Eigen::Vector3d{0.00,0.0,0}
    };

    bool thrown{false};

    try
    {
        (void)adaptImuRecord(current, 100);
    }
    catch(const std::invalid_argument&)
    {
        thrown = true;
    }
    catch(...)
    {
        thrown = false;
    }

    test.expectTrue(
        "Repeated timestamp",
        thrown
    );
}

void expectInvalid(TestRunner& test, const char* name, const RawImuRecord& current,
                   double previousTime)
{
    bool rejected{false};
    try
    {
        (void)adaptImuRecord(current, previousTime);
    }
    catch (const std::invalid_argument&)
    {
        rejected = true;
    }
    catch (...)
    {
        // A different exception must fail this check.
    }
    test.expectTrue(name, rejected);
}

void testInvalidInputs(TestRunner& test)
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    RawImuRecord record{};
    record.time = 1.0;
    expectInvalid(test, "Backwards time", record, 1.01);
    expectInvalid(test, "Previous time NaN", record, nan);
    expectInvalid(test, "Previous time -Inf", record, -inf);
    record.time = inf;
    expectInvalid(test, "Current time Inf", record, 0.0);
    record.time = nan;
    expectInvalid(test, "Current time NaN", record, 0.0);

    record.time = 1.0;
    record.deltaAngleFrd.y() = nan;
    expectInvalid(test, "Nonfinite angle", record, 0.995);
    record.deltaAngleFrd.setZero();
    record.deltaVelocityFrd.z() = inf;
    expectInvalid(test, "Nonfinite velocity increment", record, 0.995);
}

void testVariableInterval(TestRunner& test)
{
    // Identical rates across two successive intervals of different lengths.
    const RawImuRecord a{1.005, {0.001, -0.002, 0.003}, {0.005, -0.010, -0.04905}};
    const RawImuRecord b{1.015, {0.002, -0.004, 0.006}, {0.010, -0.020, -0.09810}};
    const auto first = adaptImuRecord(a, 1.0);
    const auto second = adaptImuRecord(b, a.time);
    test.expectNear("Second time", second.time, 1.015);
    test.expectNear("First dt", first.dt, 0.005);
    test.expectNear("Second dt", second.dt, 0.010);
    test.expectVectorNear("Same angular rate", second.angularVelocity, first.angularVelocity);
    test.expectVectorNear("Same specific force", second.specificForce, first.specificForce);
}

void testAdis16465(TestRunner& test)
{
    // First two timestamps and second record from the WHU sequence.
    const RawImuRecord current{
        357473.009065937,
        {0.000019030, -0.000065789, 0.000004350},
        {-0.004396243, -0.002161486, -0.049543221}
    };
    const auto sample = adaptImuRecord(current, 357473.004081971);
    test.expectNear("ADIS time", sample.time, 357473.009065937);
    // Decimal timestamps lose precision when represented as doubles.
    test.expectNear("ADIS dt", sample.dt, 0.004983966, 1e-10);
    test.expectVectorNear("ADIS angular rate", sample.angularVelocity,
        Eigen::Vector3d{-0.000065789, 0.000019030, -0.000004350} / 0.004983966, 1e-9);
    test.expectVectorNear("ADIS specific force", sample.specificForce,
        Eigen::Vector3d{-0.002161486, -0.004396243, 0.049543221} / 0.004983966, 2e-7);
}

} // namespace

int main()
{
    TestRunner test{"ImuAdapter"};
    testNormal(test);
    testStatic(test);
    testDuplicateTimestamp(test);
    testInvalidInputs(test);
    testVariableInterval(test);
    testAdis16465(test);
    return test.summary();
}
