#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <cmath>
#include <iostream>

int main() {
    constexpr double kPi = 3.14159265358979323846;
    const Eigen::Quaterniond q(Eigen::AngleAxisd(kPi / 2.0, Eigen::Vector3d::UnitZ()));
    const Eigen::Vector3d east(1.0, 0.0, 0.0);
    const Eigen::Vector3d expected_north(0.0, 1.0, 0.0);

    const Eigen::Vector3d result = q * east;
    const double err = (result - expected_north).norm();

    std::cout << "result = " << result.transpose() << ", err = " << err << "\n";
    return (err < 1e-12) ? 0 : 1;
}
