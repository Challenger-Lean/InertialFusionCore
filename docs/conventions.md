# InertialFusionCore — Mathematical Conventions

本文档定义 InertialFusionCore 项目统一使用的坐标系、姿态表示、坐标变换及物理单位，适用于 IMU 数据处理、捷联惯导解算、GNSS/INS 松组合定位及状态估计模块。

## 1. Navigation Frame（导航坐标系）

本项目采用局部东-北-天坐标系（East-North-Up，ENU）作为导航坐标系，记为 $n$ 系。

| Axis | Direction | Description |
|------|-----------|-------------|
| X | East | 东 |
| Y | North | 北 |
| Z | Up | 天 |

导航坐标系满足右手定则：

$$
\mathbf e_E \times \mathbf e_N = \mathbf e_U
$$

导航系中的位置、速度和加速度分别表示为：

$$
\mathbf p^n =
\begin{bmatrix}
p_E\\
p_N\\
p_U
\end{bmatrix},
\quad
\mathbf v^n =
\begin{bmatrix}
v_E\\
v_N\\
v_U
\end{bmatrix},
\quad
\mathbf a^n =
\begin{bmatrix}
a_E\\
a_N\\
a_U
\end{bmatrix}
$$

第一版采用局部恒定重力模型，忽略地球自转影响。

重力加速度大小取 $g=9.81\ \mathrm{m/s^2}$，重力向量为：

$$
\mathbf g^n =
\begin{bmatrix}
0\\
0\\
-g
\end{bmatrix}
$$

## 2. Body Frame（机体坐标系）

本项目采用右-前-上坐标系（Right-Forward-Up，RFU）作为机体坐标系，记为 $b$ 系。

| Axis | Direction | Description |
|------|-----------|-------------|
| X | Right | 载体右侧 |
| Y | Forward | 载体前方 |
| Z | Up | 载体上方 |

机体坐标系与载体固连，并满足右手定则：

$$
\mathbf e_R \times \mathbf e_F = \mathbf e_U
$$

IMU 测量的角速度与比力经过必要的安装方向及坐标轴转换后，统一使用机体坐标系表示：

$$
\boldsymbol{\omega}^b =
\begin{bmatrix}
\omega_x\\
\omega_y\\
\omega_z
\end{bmatrix},
\quad
\mathbf f^b =
\begin{bmatrix}
f_x\\
f_y\\
f_z
\end{bmatrix}
$$

当载体水平放置且前方朝向正北时，机体坐标系与导航坐标系的各坐标轴方向一致。

## 3. Coordinate Transformation（坐标变换）

本项目统一使用列向量，旋转矩阵采用左乘形式。

旋转矩阵的下标表示源坐标系，上标表示目标坐标系。

| Symbol | Description |
|--------|-------------|
| $\mathbf v^b$ | 向量在机体系中的坐标表示 |
| $\mathbf v^n$ | 向量在导航系中的坐标表示 |
| $\mathbf R_b^n$ | 从机体系到导航系的旋转矩阵 |
| $\mathbf R_n^b$ | 从导航系到机体系的旋转矩阵 |

### 3.1 Body to Navigation

将机体系中的向量转换到导航系：

$$
\mathbf v^n = \mathbf R_b^n \mathbf v^b
$$

旋转矩阵的三个列向量分别为机体系三个单位坐标轴在导航系中的坐标表示：

$$
\mathbf R_b^n =
\begin{bmatrix}
\mathbf e_{x_b}^n &
\mathbf e_{y_b}^n &
\mathbf e_{z_b}^n
\end{bmatrix}
$$

机体系与导航系方向完全一致时：

$$
\mathbf R_b^n = \mathbf I_3
$$

### 3.2 Navigation to Body

将导航系中的向量转换到机体系：

$$
\mathbf v^b = \mathbf R_n^b \mathbf v^n
$$

由于旋转矩阵具有正交性：

$$
\mathbf R_n^b =
(\mathbf R_b^n)^{-1}
=
(\mathbf R_b^n)^T
$$

因此：

$$
\mathbf v^b =
(\mathbf R_b^n)^T \mathbf v^n
$$

### 3.3 Rotation Matrix Properties

合法的三维旋转矩阵属于特殊正交群 $SO(3)$，满足：

$$
\mathbf R^T \mathbf R = \mathbf I_3
$$

$$
\det(\mathbf R)=1
$$

$$
\mathbf R^{-1}=\mathbf R^T
$$

旋转变换保持向量的欧氏长度不变：

$$
\|\mathbf R\mathbf v\|_2
=
\|\mathbf v\|_2
$$

在浮点数计算中，上述性质通过数值误差容限进行验证。

### 3.4 Active and Passive Rotation

主动旋转（Active Rotation）表示坐标系保持不变，物理向量发生旋转。

被动旋转（Passive Rotation）表示物理向量保持不变，改变描述该向量的坐标系。

对于相同的旋转轴与旋转角度，两种变换矩阵满足：

$$
\mathbf R_{\mathrm{passive}}
=
\mathbf R_{\mathrm{active}}^T
=
\mathbf R_{\mathrm{active}}^{-1}
$$

## 4. Heading Angle（航向角）

### 4.1 Definition

航向角记为 $\psi$，定义为载体前方在水平面上的投影相对于正北方向的角度。

本项目采用以下约定：

- 正北方向为航向角零点。
- 从上方俯视，顺时针旋转为正。
- 航向角统一使用弧度进行内部计算。
- 航向角标准表示范围为 $[0,2\pi)$。

| Heading | Degree | Radian |
|---------|--------|--------|
| North | 0° | $0$ |
| East | 90° | $\pi/2$ |
| South | 180° | $\pi$ |
| West | 270° | $3\pi/2$ |

航向角正方向与右手定则下绕导航系正 Z 轴的主动旋转正方向相反。

### 4.2 Horizontal Rotation Matrix

当载体保持水平，仅存在航向角变化时，机体系到导航系的旋转矩阵为：

$$
\mathbf R_b^n(\psi)=
\begin{bmatrix}
\cos\psi & \sin\psi & 0\\
-\sin\psi & \cos\psi & 0\\
0 & 0 & 1
\end{bmatrix}
$$

导航系到机体系的旋转矩阵为：

$$
\mathbf R_n^b(\psi)=
\begin{bmatrix}
\cos\psi & -\sin\psi & 0\\
\sin\psi & \cos\psi & 0\\
0 & 0 & 1
\end{bmatrix}
$$

上述公式仅适用于载体水平放置的情况。

### 4.3 Special Cases

载体水平放置时，各特殊航向角对应的机体坐标轴方向如下：

| Heading | Body X (Right) | Body Y (Forward) | Body Z (Up) |
|---------|----------------|------------------|-------------|
| 0° | East | North | Up |
| 90° | South | East | Up |
| 180° | West | South | Up |
| 270° | North | West | Up |

这些特殊情况用于旋转矩阵及坐标变换模块的单元测试。

## 5. Frame Conversion（坐标系转换）

外部数据集可能采用与本项目不同的坐标系约定。

所有外部数据在进入核心算法模块之前，应在数据适配层完成必要的坐标系转换与单位转换。

### 5.1 FRD to RFU

FRD（Forward-Right-Down）坐标系定义如下：

| Axis | FRD | RFU |
|------|-----|-----|
| X | Forward | Right |
| Y | Right | Forward |
| Z | Down | Up |

坐标转换关系为：

$$
\begin{cases}
x_{RFU}=y_{FRD}\\
y_{RFU}=x_{FRD}\\
z_{RFU}=-z_{FRD}
\end{cases}
$$

对应换轴矩阵为：

$$
\mathbf R_{FRD}^{RFU}=
\begin{bmatrix}
0&1&0\\
1&0&0\\
0&0&-1
\end{bmatrix}
$$

因此：

$$
\mathbf v^{RFU}
=
\mathbf R_{FRD}^{RFU}
\mathbf v^{FRD}
$$

该变换适用于采用上述轴向约定的角速度、比力、角增量及速度增量。

### 5.2 NED to ENU

NED（North-East-Down）坐标系定义如下：

| Axis | NED | ENU |
|------|-----|-----|
| X | North | East |
| Y | East | North |
| Z | Down | Up |

坐标转换关系为：

$$
\begin{cases}
x_{ENU}=y_{NED}\\
y_{ENU}=x_{NED}\\
z_{ENU}=-z_{NED}
\end{cases}
$$

对应换轴矩阵为：

$$
\mathbf R_{NED}^{ENU}=
\begin{bmatrix}
0&1&0\\
1&0&0\\
0&0&-1
\end{bmatrix}
$$

因此：

$$
\mathbf v^{ENU}
=
\mathbf R_{NED}^{ENU}
\mathbf v^{NED}
$$

### 5.3 Conversion Properties

上述两种换轴矩阵在数值上相同，均记为：

$$
\mathbf C=
\begin{bmatrix}
0&1&0\\
1&0&0\\
0&0&-1
\end{bmatrix}
$$

该矩阵满足：

$$
\mathbf C^{-1}=\mathbf C^T=\mathbf C
$$

$$
\mathbf C^2=\mathbf I_3
$$

$$
\det(\mathbf C)=1
$$

因此，正向与反向换轴可以使用相同的矩阵。

## 6. Units（单位约定）

本项目核心算法统一采用国际单位制（SI）。

| Quantity | Symbol | Unit |
|----------|--------|------|
| 时间 | $t$ | s |
| 采样间隔 | $\Delta t$ | s |
| 距离 | $d$ | m |
| 位置 | $\mathbf p$ | m |
| 速度 | $\mathbf v$ | m/s |
| 加速度 | $\mathbf a$ | m/s² |
| 比力 | $\mathbf f$ | m/s² |
| 重力加速度 | $g$ | m/s² |
| 角度 | $\theta$ | rad |
| 航向角 | $\psi$ | rad |
| 角速度 | $\boldsymbol{\omega}$ | rad/s |
| 角增量 | $\Delta\boldsymbol{\theta}$ | rad |
| 速度增量 | $\Delta\mathbf v$ | m/s |
| 采样频率 | $f_s$ | Hz |
| 陀螺仪零偏 | $\mathbf b_g$ | rad/s |
| 加速度计零偏 | $\mathbf b_a$ | m/s² |

### 6.1 Angle Conversion

角度制转换为弧度制：

$$
\theta_{rad}=
\theta_{deg}\frac{\pi}{180}
$$

弧度制转换为角度制：

$$
\theta_{deg}=
\theta_{rad}\frac{180}{\pi}
$$

角度制仅用于外部数据适配、参数输入及结果展示。

### 6.2 IMU Increment Conversion

对于以角增量和比力积分增量形式输出的 IMU 数据，若核心算法接口需要区间平均角速度和平均比力，则进行如下转换：

$$
\overline{\boldsymbol{\omega}}_k^b
=
\frac{\Delta\boldsymbol{\theta}_k^b}
{\Delta t_k}
$$

$$
\overline{\mathbf f}_k^b
=
\frac{\Delta\mathbf v_k^b}
{\Delta t_k}
$$

其中：

$$
\Delta t_k=t_k-t_{k-1}>0
$$

数据适配层负责核对原始数据的物理含义、时间戳对应区间及单位。

禁止对同一测量数据重复执行增量与平均值之间的转换。

## 7. 四元数约定

### 7.1 表达形式

项目采用 Hamilton 四元数，实部在前。

$$
q=(w,x,y,z)=(w,\mathbf u)
$$

姿态四元数必须满足单位模长约束。

$$
\|q\|=1
$$

### 7.2 姿态方向

姿态四元数采用 $q_b^n$，表示从机体系 RFU 到导航系 ENU 的旋转。

$$
(0,\mathbf v^n)
=q_b^n\otimes(0,\mathbf v^b)\otimes(q_b^n)^*
$$

对应的旋转矩阵表达为

$$
\mathbf v^n=\mathbf R_b^n\mathbf v^b
$$

### 7.3 姿态更新

机体系表达的旋转增量采用右乘。

$$
q_{b,k+1}^n=q_{b,k}^n\otimes\Delta q^b
$$

导航系表达的旋转增量采用左乘。

$$
q_{b,k+1}^n=\Delta q^n\otimes q_{b,k}^n
$$

姿态递推后进行归一化，抑制浮点误差累积。

### 7.4 Eigen 使用约定

统一使用 Eigen::Quaterniond。

- 构造函数顺序为 (w, x, y, z)。
- coeffs() 返回顺序为 (x, y, z, w)。
- vec() 返回虚部 (x, y, z)。
- 角度统一采用弧度制。

### 7.5 双覆盖性质

单位四元数 q 和 -q 表示相同的旋转。

$$
\mathbf R(q)=\mathbf R(-q)
$$

旋转等价性判断统一使用 isSameRotation()。

$$
\min(\|q_1-q_2\|_2,\|q_1+q_2\|_2)
\leq\varepsilon
$$

默认容差为 $10^{-12}$。

## 8. SO(3) 与旋转向量约定

### 8.1 旋转向量

旋转向量定义为

$$
\boldsymbol\phi=\theta\mathbf n
$$

其中，旋转角度采用弧度制，旋转方向遵循右手定则。

旋转向量的模长表示旋转角度，非零旋转向量的方向表示旋转轴。

### 8.2 反对称矩阵

统一使用 skew() 构造反对称矩阵。

$$
[\mathbf a]_\times=
\begin{bmatrix}
0&-a_z&a_y\\
a_z&0&-a_x\\
-a_y&a_x&0
\end{bmatrix}
$$

满足

$$
[\mathbf a]_\times\mathbf b
=\mathbf a\times\mathbf b
$$

### 8.3 指数映射

统一使用 expSO3() 将旋转向量转换为旋转矩阵。

$$
\mathbf R=\exp([\boldsymbol\phi]_\times)
$$

采用 Rodrigues 公式计算。

当旋转角度小于 1e-4 rad 时，使用泰勒展开计算相关系数。

零旋转向量对应单位旋转矩阵。

### 8.4 旋转向量与四元数

统一使用 rotationVectorToQuaternion() 将旋转向量转换为单位四元数。

$$
q=
\left(
\cos\frac{\theta}{2},
\frac{\sin(\theta/2)}{\theta}\boldsymbol\phi
\right)
$$

小角度处理阈值为 1e-4 rad。

零旋转向量对应单位旋转四元数。

### 8.5 IMU 旋转增量

角速度单位为 rad/s，角增量单位为 rad。

忽略导航系自身转动，且采样间隔内机体系角速度恒定时，经过零偏补偿的角速度对应的旋转增量为

$$
\boldsymbol\phi=\boldsymbol\omega^b\Delta t
$$

若输入已经是角增量，则不得再次乘以采样间隔。

机体系旋转增量统一采用右乘更新。

$$
\mathbf R_{k+1}=\mathbf R_k\exp([\boldsymbol\phi]_\times)
$$

$$
q_{k+1}=q_k\otimes\Delta q^b
$$
