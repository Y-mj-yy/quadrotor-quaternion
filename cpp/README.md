# 四旋翼刚体仿真（C++ 版）

[MATLAB 版本](../readme.md) 的 C++ 重写。物理模型完全一致：用单位四元数表示姿态并积分，输出时再换算成欧拉角；只依赖 C++ 标准库，不需要任何第三方库。

## 与 MATLAB 版本的差异

| 项目 | MATLAB | C++（本目录） |
| --- | --- | --- |
| 求解器 | `ode45`（变步长） | 固定步长四阶 Runge–Kutta |
| 步长 | 自适应 | `dt = 0.02 s`，共 250 步（0–5 s） |
| 输出 | 4 张子图 | 17 列 CSV（重定向到文件），示例见 `forward.csv` |

因为步长固定，这里的步数是**积分步数**，与 MATLAB 版“每 0.02 s 输出一次”在数值上可能有细微差别。

## 编译与运行

### Visual Studio

1. 打开 `quadrotor_c++.slnx`（需要 VS 2022 17.13 及以上；更老的版本请新建空 C++ 控制台项目，再把 `源.cpp` 加进去）
2. 顶部工具栏选择 `x64` + `Release`
3. `Ctrl + F5` 运行

### 命令行（MSVC）

```bat
cl /EHsc /O2 源.cpp
源.exe > forward.csv
```

### 命令行（g++ / clang++）

```bash
g++ -O2 -std=c++17 -o quadrotor 源.cpp
./quadrotor > forward.csv
```

程序把结果直接打印到标准输出（表头 + 250 行数据），所以用 `>` 重定向即可得到 CSV。

## 输出格式

共 17 列，逗号分隔，表头为：

| 序号 | 列名 | 含义 |
| --- | --- | --- |
| 1 | `time_s` | 时间 (s) |
| 2–4 | `x_m, y_m, z_m` | 地面系位置 (m)，`z` 轴向下，初始 `z = -2` 表示在参考面上方 2 m |
| 5–7 | `vx, vy, vz_m_s` | 地面系速度 (m/s) |
| 8–11 | `quat_q0 … quat_q3` | 姿态四元数（标量在前） |
| 12–14 | `body_p, q, r_rad_s` | 机体系角速度 (rad/s) |
| 15–17 | `roll_phi, pitch_theta, yaw_psi_deg` | 由四元数换算的欧拉角（度） |

## 切换工况

修改 `源.cpp` 里 `main()` 开头的 `choice`：

```cpp
int choice = 3;   // 1 悬停，2 偏航，3 向前飞，4 向后飞，5 向左飞
                  // 6 向右飞，7 斜向飞行，8 向上飞，9 向下飞
```

倾斜工况按初始姿态把总推力设为 `mg / (cos φ cos θ)`，使竖直分量抵消重力；油门在积分开始前算一次，仿真期间保持不变。

## 文件说明

| 文件 | 说明 |
| --- | --- |
| `源.cpp` | 全部实现：模型参数、RK4 积分、四元数→欧拉角换算、CSV 输出 |
| `quadrotor_c++.slnx` / `.vcxproj` / `.vcxproj.filters` | Visual Studio 工程 |
| `forward.csv` | 「向前飞」工况的一次仿真输出（示例） |
| `forward.svg` | 由该 CSV 绘制的轨迹/姿态曲线 |
