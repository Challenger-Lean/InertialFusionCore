#!/usr/bin/env python3

"""N1.4.1 | ADIS16465 静止候选与运动特征分析。"""

from pathlib import Path

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np


# 数据集目录与分析结果目录
ROOT = Path.home() / "datasets/awesome-gins-datasets/ADIS16465/ADIS16465"
OUT = Path("build/imu_analysis")

# 四种候选静止检测特征
NAMES = ("mean_w", "std_w", "gravity_error", "std_f")

# 根据参考速度划分的运动状态
GROUPS = ("low", "slow", "moving")


def load_data():
    """读取 IMU 和参考轨迹，并将 IMU 增量转换为 RFU 测量值。"""

    raw = np.loadtxt(ROOT / "ADIS16465.txt")

    # 只读取参考轨迹中的时间戳以及三轴速度
    ref = np.loadtxt(ROOT / "truth.nav", usecols=(1, 5, 6, 7))

    # 使用真实采样时间间隔，避免假设固定采样频率
    dt = np.diff(raw[:, 0])

    if np.any(dt <= 0) or np.any(np.diff(ref[:, 0]) <= 0):
        raise ValueError("Non-increasing timestamps")

    # 原始数据列顺序
    # time, dTheta_F, dTheta_R, dTheta_D, dV_F, dV_R, dV_D
    #
    # 调整为 RFU，并将角增量、速度增量转换为角速度和比力
    # 第一行仅用于计算下一条记录的时间间隔
    rates = raw[1:, [2, 1, 3, 5, 4, 6]] / dt[:, None]

    # Down -> Up，两个 Z 轴均需要改变符号
    rates[:, [2, 5]] *= -1

    # 速度模长在 NED 与 ENU 中相同，无需额外换轴
    speed = np.linalg.norm(ref[:, 1:], axis=1)

    return raw[1:, 0], rates, ref[:, 0], speed


def features(samples):
    """计算一个时间窗口内的四种 IMU 特征。"""

    # 每列分别计算均值和总体标准差
    mean = samples.mean(axis=0)
    std = samples.std(axis=0)

    norm = np.linalg.norm

    mean_w = norm(mean[:3])
    std_w = norm(std[:3])

    gravity_error = abs(norm(mean[3:]) - 9.81)
    std_f = norm(std[3:])

    return mean_w, std_w, gravity_error, std_f


def analyze(time, rates, ref_time, speed, width):
    """按参考速度进行离线分组，比较不同运动状态的 IMU 特征。"""

    # 只分析 IMU 与参考轨迹的共同覆盖区间
    first = int(np.ceil(max(time[0], ref_time[0])))
    last = int(np.floor(min(time[-1], ref_time[-1])))

    groups = {name: [] for name in GROUPS}

    skipped = 0

    # 窗口每次向前移动 1 秒
    for start in range(first, last - width + 1):

        bounds = (start, start + width)

        # 两种传感器具有不同的时间戳和采样频率
        # 分别查找各自在当前窗口内的记录
        i, j = np.searchsorted(time, bounds)
        a, b = np.searchsorted(ref_time, bounds)

        window_speed = speed[a:b]

        # 要求整个窗口都属于同一种运动状态
        if window_speed.max() <= 0.1:
            group = "low"

        elif window_speed.min() >= 2.0:
            group = "moving"

        elif window_speed.min() > 0.1 and window_speed.max() < 2.0:
            group = "slow"

        else:
            # 排除跨越多个速度类别的混合窗口
            skipped += 1
            continue

        groups[group].append(features(rates[i:j]))

    # 输出各组的 P5、P50、P95 分位数
    print(f"\n{width}s, mixed={skipped} | {NAMES}")

    for name, rows in groups.items():
        print(f"{name} n={len(rows)}")

        if rows:
            print(np.percentile(rows, [5, 50, 95], axis=0))

    return groups


def main():
    np.set_printoptions(precision=6, suppress=True)

    time, rates, ref_time, speed = load_data()

    OUT.mkdir(parents=True, exist_ok=True)

    # --------------------------------------------------------
    # 实验一：分析 N1.3 中使用的 20 秒低速候选区间
    # --------------------------------------------------------

    mask = (time >= 357780) & (time < 357800)

    sample = rates[mask]

    print("S1 n =", len(sample), "| wx wy wz fx fy fz")

    print("mean", sample.mean(axis=0))
    print("std ", sample.std(axis=0))

    # 计算每帧比力相对于平均比力的偏差模长
    # 观察较大的波动是普遍存在，还是由少量异常点造成
    residual = np.linalg.norm(
        sample[:, 3:] - sample[:, 3:].mean(axis=0),
        axis=1
    )

    print(
        "force residual P50/P95/P99/max",
        np.percentile(residual, [50, 95, 99, 100])
    )

    # --------------------------------------------------------
    # 实验二：比较 1、2、5 秒窗口的特征分布
    # --------------------------------------------------------

    fig, axes = plt.subplots(
        3, 4,
        figsize=(14, 9),
        layout="constrained"
    )

    for row, width in enumerate((1, 2, 5)):

        groups = analyze(time, rates, ref_time, speed, width)

        for col, name in enumerate(NAMES):

            ax = axes[row, col]

            # 使用经验累积分布函数（ECDF）比较不同类别
            for label, rows in groups.items():

                if not rows:
                    continue

                values = np.sort(np.asarray(rows)[:, col])

                probability = np.arange(1, len(values) + 1) / len(values)

                ax.step(
                    values,
                    probability,
                    where="post",
                    label=label
                )

            # 不同运动状态的特征可能相差多个数量级
            ax.set_xscale("symlog", linthresh=1e-5)

            unit = "rad/s" if col < 2 else "m/s²"

            ax.set_title(f"{width}s {name} ({unit})")
            ax.grid(alpha=0.3)

        axes[row, 0].set_ylabel("Cumulative fraction")

    axes[0, 0].legend()

    # 保存图片，兼容没有图形界面的 Linux 环境
    fig.savefig(OUT / "imu_features.png", dpi=150)

    plt.close(fig)


if __name__ == "__main__":
    main()
