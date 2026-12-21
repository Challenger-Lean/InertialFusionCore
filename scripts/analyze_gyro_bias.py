#!/usr/bin/env python3

"""N1.5.2 | 陀螺仪零偏估计时长与跨停车段稳定性分析。"""

import numpy as np

from analyze_imu import load_data


# 首次静止候选确认时刻、参考低速结束时刻
# 结束时刻仅用于离线实验
stops = {
    "S1": (357777, 357809.6573),
    "S2": (358161, 358180.5375),
    "S3": (358795, 358817.4879),
    "S4": (358863, 358874.7729),
}

# 复用已有的数据读取和坐标转换逻辑
time, rates, _, _ = load_data()

np.set_printoptions(precision=8, suppress=True)

norm = np.linalg.norm

# 保存不同停车段、不同估计时长对应的零偏
means = {}


# --------------------------------------------------------
# 实验一：不同估计时长下的三轴零偏
# --------------------------------------------------------

print("Experiment 1 | Gyroscope bias estimation")
print("Unit: rad/s | RFU")

for name, (start, limit) in stops.items():

    for width in (1, 3, 5, 10, 20):

        end = start + width

        # 禁止跨越停车段结束时刻
        if end > limit:
            print(name, width, "s unavailable")
            continue

        # 按照左闭右开区间提取 IMU 数据
        i, j = np.searchsorted(time, [start, end])

        # 确保数据完整，且不存在明显时间中断
        if (i == 0 or j == len(time) or i == j
                or np.any(np.diff(time[i-1:j+1]) > 0.05)):
            raise ValueError((name, width, "incomplete IMU coverage"))

        # 仅提取 RFU 三轴角速度
        w = rates[i:j, :3]

        if not np.isfinite(w).all():
            raise ValueError((name, width, "invalid gyro"))

        # 分别计算三个轴的算术平均值
        bias = w.mean(axis=0)

        means[name, width] = bias

        # 当前样本对应的实际采样间隔之和
        dt_sum = time[j-1] - time[i-1]

        print(
            f"{name} [{start},{end}) "
            f"{width:2d}s dt_sum={dt_sum:.6f} n={j-i}",
            bias
        )


# --------------------------------------------------------
# 实验二：使用 S1 估计的零偏补偿后续停车段
# --------------------------------------------------------

print("\nExperiment 2 | Cross-segment validation")
print("Unit: rad/s | RFU")

for name in ("S2", "S3", "S4"):

    # 固定使用后续停车段确认后的 10 秒作为验证数据
    raw = means[name, 10]

    print(f"\n{name} before", raw, f"norm={norm(raw):.8f}")

    for width in (1, 3, 5, 10, 20):

        # 使用 S1 不同估计时长得到的零偏进行补偿
        residual = raw - means["S1", width]

        print(
            f"S1 {width:2d}s after",
            residual,
            f"norm={norm(residual):.8f}"
        )
