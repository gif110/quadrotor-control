# quadrotor-control

无人机控制方向个人研究与工程仓库（狭小空间安全约束 CBF + 抗扰精密轨迹跟踪 NMPC/ESO）。

详细个人时间表与关卡清单见 [ROADMAP.md](./ROADMAP.md)。

## 环境要求

- Ubuntu 20.04 LTS（保持 ROS Noetic 生态，不升级主系统）
- `g++`（支持 C++17）
- `cmake` >= 3.10
- `libeigen3-dev` >= 3.3

## 目录结构

```text
quadrotor-control/
├── CMakeLists.txt                # CMake 统一构建配置（产物全部进 build/）
├── ROADMAP.md                    # 冻结版个人时间表与每周打卡清单
├── README.md                     # 仓库说明
├── exercises/                    # 基础手敲练习（按周/天归档）
│   └── week1/
│       ├── day1_vec3/            # Day 1：C++ 类与 Vec3 运算符重载
│       │   ├── vec3.h
│       │   ├── test_vec3.cpp
│       │   └── demo.cpp
│       ├── day2/                 # Day 2：旋转矩阵、Eigen 与四旋翼动力分配
│       │   ├── rot_demo.cpp
│       │   ├── eigen_demo.cpp
│       │   └── quad_mix.cpp
│       └── day4/                 # Day 4：三区动力学、定深 PID、横滚 PD、倾斜推力
│           ├── three_zone_1d.cpp
│           ├── three_zone_gain_schedule.cpp
│           ├── three_zone_skeleton.cpp
│           ├── depth_pid.cpp
│           ├── roll_pd.cpp
│           └── tilt_thrust.cpp
└── src/                          # 主线工程代码（后续四旋翼 C++ 仿真放这里）
    └── eigen_check.cpp
```

## 编译与运行

```bash
cmake -S . -B build
cmake --build build -j

# 运行示例
./build/test_vec3
./build/vec3_demo
./build/rot_demo
./build/eigen_demo
./build/quad_mix
./build/eigen_check
```
