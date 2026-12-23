#!/usr/bin/env python3

"""N1.6.4 静止初始姿态估计与参考姿态对照。"""

import numpy as np

from analyze_imu import load_data, ROOT


# 已确认的四段静止候选起始时刻
starts = {
    "S1": 357777,
    "S2": 358161,
    "S3": 358795,
    "S4": 358863,
}

duration = 5

# 复用已有的 IMU 数据读取及 RFU 坐标转换
time, rates, _, _ = load_data()

# 读取参考轨迹
# time, roll, pitch, heading
ref = np.loadtxt(
    ROOT / "truth.nav",
    usecols=(1, 8, 9, 10)
)

errors = []

np.set_printoptions(precision=8, suppress=True)

for name, start in starts.items():

    end = start + duration

    # 提取相同时间区间的 IMU 和参考姿态
    i, j = np.searchsorted(time, [start, end])

    a, b = np.searchsorted(ref[:, 0], [start, end])

    if i == j or a == b:
        raise ValueError(f"{name}: empty window")

    # RFU 三轴比力
    force = rates[i:j, 3:6]

    # 先计算向量平均值
    mean_force = force.mean(axis=0)

    fx, fy, fz = mean_force

    # 平均比力模长
    force_norm = np.linalg.norm(mean_force)

    # 根据静止比力计算横滚角与俯仰角
    roll = np.arctan2(-fx, fz)

    pitch = np.arctan2(
        fy,
        np.hypot(fx, fz)
    )

    # 弧度转换为角度
    estimated = np.rad2deg([roll, pitch])

    # 相同区间内的参考横滚角、俯仰角均值
    reference = ref[a:b, 1:3].mean(axis=0)

    # 估计值减去参考值
    error = estimated - reference

    errors.append(error)

    print(f"\n========== {name} ==========")

    print(f"Time: [{start}, {end})")
    print("IMU samples:", j - i)
    print("REF samples:", b - a)

    print("Mean force (RFU):", mean_force)
    print("Force norm:", force_norm)

    print("Estimated [roll, pitch] deg:", estimated)
    print("Reference [roll, pitch] deg:", reference)
    print("Error     [roll, pitch] deg:", error)


# 全部停车段的误差统计
errors = np.asarray(errors)

print("\n========== SUMMARY ==========")

print(
    "Mean error [deg]:",
    errors.mean(axis=0)
)

print(
    "MAE [deg]:",
    np.abs(errors).mean(axis=0)
)

print(
    "RMSE [deg]:",
    np.sqrt(np.mean(errors ** 2, axis=0))
)

print(
    "Max absolute error [deg]:",
    np.max(np.abs(errors), axis=0)
)
