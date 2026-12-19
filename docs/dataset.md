# InertialFusionCore 车载数据集与读取验证

本项目使用武汉大学 i2Nav 团队的 [Awesome GINS Dataset](https://github.com/i2Nav-WHU/awesome-gins-datasets/tree/9f9629e)，选取 ADIS16465、同车 GNSS RTK 定位结果及对应的参考轨迹。数据版本为 `9f9629e`，本文的读取器验收基线为 `a59d426`。

感谢 Hailiang Tang、Xiaoji Niu、Tisheng Zhang 及武汉大学 i2Nav 团队提供数据。研究使用请遵循上游 README 的引用与致谢要求。原始数据放在项目仓库外，本文不假定已获得再分发许可。

## 获取数据

在 Linux 或 WSL 中安装 Git 和提供 `7z` 命令的解压工具。首次下载时执行以下命令。已有同版本数据可直接使用。

```bash
DATA="$HOME/datasets/awesome-gins-datasets"
mkdir -p "$HOME/datasets"
git clone https://github.com/i2Nav-WHU/awesome-gins-datasets.git "$DATA"
git -C "$DATA" checkout --detach 9f9629e
7z x "$DATA/ADIS16465/ADIS16465.7z" -o"$DATA/ADIS16465"
7z x "$DATA/GNSS RTK/GNSS_RTK.pos.7z" -o"$DATA/GNSS RTK"
```

## 复现读取验证

在项目根目录执行。依赖 C++17、Eigen3、CMake、CTest 和 Python 3.9 或更高版本。数据检查脚本仅使用 Python 标准库。

```bash
DATA="$HOME/datasets/awesome-gins-datasets"
BUILD_DIR=$(mktemp -d)
cmake -S . -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Debug
cmake --build "$BUILD_DIR" --parallel
ctest --test-dir "$BUILD_DIR" --output-on-failure

python3 scripts/check_dataset.py "$DATA"
"$BUILD_DIR/test_imu_reader" "$DATA/ADIS16465/ADIS16465/ADIS16465.txt"
"$BUILD_DIR/test_gnss_reader" "$DATA/GNSS RTK/GNSS_RTK.pos"
"$BUILD_DIR/test_reference_reader" "$DATA/ADIS16465/ADIS16465/truth.nav"
```

CTest 使用独立的小型测试数据。最后三条命令传入文件路径，分别验证完整序列。全量测试中的样本数、时间戳和缺测位置仅适用于上述版本。

## 字段与转换约定

三个文本文件均按空白分隔。时间使用同一周内的 GNSS 周内秒，内部用 double 表示。参考文件首行周数为 0，保留原值，不据此确定绝对日期。当前读取器要求时间严格递增，不处理跨周。

| 文件 | 原始字段顺序 | 内部输出 |
|---|---|---|
| ADIS16465.txt | 周内秒、三轴角增量 rad、三轴速度增量 m/s | ImuSample，含时刻、间隔、RFU 平均角速度 rad/s 和比力 m/s² |
| GNSS_RTK.pos | 周内秒、纬度和经度 °、大地高 m、北东天位置标准差 m | GnssMeasurement，经纬度 rad、高度 m、东北天标准差 m |
| truth.nav | 周数、周内秒、纬度和经度 °、大地高 m、北东地速度 m/s、横滚俯仰航向 ° | ReferenceState，经纬度 rad、高度 m、ENU 速度 m/s、RFU 到 ENU 的单位四元数 qbn |

- IMU 首条记录只建立时间基准。当前实现将第 k 条增量归于前一时刻至当前时刻，按实际时间差除一次。FRD 到 RFU 将 (x, y, z) 映射为 (y, x, −z)。输出尚未补偿零偏和重力。进入 N2 前复核增量区间的时间戳定义。
- GNSS 首条直接输出。标准差仅交换北、东顺序，保留正值，构造协方差时再平方。位置仍为 WGS-84 大地坐标。ADIS16465 天线杆臂按 IMU 指向天线记录，FRD 为 (−0.073, 0.302, 0.087) m，RFU 为 (0.302, −0.073, −0.087) m。读取阶段不做杆臂补偿。
- 参考速度从 (N, E, D) 转成 (E, N, −D)。按 [KF-GINS 姿态约定](https://github.com/i2Nav-WHU/KF-GINS) 使用列向量，原始矩阵为 Rz(yaw) Ry(pitch) Rx(roll)。左乘 NED 到 ENU 的换轴矩阵，右乘 FRD 到 RFU 换轴矩阵的转置，再转为 qbn。参考姿态的正负等价四元数表示同一旋转。

## 实测基线

2026-12-19，WSL2 Ubuntu 24.04，GNU C++ 13.3.0，独立 Debug 构建，CTest 9/9 通过。以下全量结果来自各读取器分别运行的记录。

| 数据源 | 原始条数 | 输出条数 | 首条输出时间 s | 末条输出时间 s | 全量检查 |
|---|---:|---:|---:|---:|---:|
| IMU | 324222 | 324221 | 357473.009065937 | 359089.998792010 | 8/8 |
| GNSS | 1616 | 1616 | 357473.000 | 359089.000 | 7/7 |
| 参考轨迹 | 325012 | 325012 | 357473.0071 | 359089.9880 | 14/14 |

- IMU 首个原始时刻为 357473.004081971 s。间隔范围为 4.964962 至 5.007958 ms，中位数为 4.987957 ms。不要固定使用 5 ms。
- GNSS 为 1 Hz，358684 s 后直接到 358686 s。保留 358685 s 缺测，不插入观测。末行无换行时仍须读取。
- 参考轨迹间隔为 2.0 至 5.1 ms，中位数为 5 ms。保留 1443 个小于 2.5 ms 的间隔。全程四元数模长最大绝对误差为 2.22 × 10⁻¹⁶，仅反映单位性。
- 三路输出时间范围的交集为 [357473.009065937, 359089.000000000] s，包含 1615 条 GNSS 观测。按时间戳对齐，不按数组下标配对。该范围不保证每个时刻都有观测。

## 静态初始化与评价边界

参考轨迹三维速度不超过 0.1 m/s 时，起始连续低速仅 0.885 s。N1 优先在 [357780, 357800] s 检查 IMU 波动，该窗口位于 36.25 s 的低速段内部。可另用 [358157.1025, 358180.5375] s 做独立验证。

这些区间仅用于离线筛选。静止判定仍需检查 IMU，不把后续停车估计的零偏用于更早的在线状态。静态倾斜估计不能单独提供航向。若回放使用外部初值，应记录来源。评价前核实参考点、轨迹生成方式和与输入 GNSS 的相关性，当前结果只证明数据读取及转换通过检查。
