# quadrotor-control

无人机控制方向个人研究与工程仓库（狭小空间安全约束 CBF + 抗扰精密轨迹跟踪 NMPC/ESO）。

详细个人时间表与关卡清单见 [ROADMAP.md](./ROADMAP.md)。

## 环境要求

- Ubuntu 20.04 LTS（保持 ROS Noetic 生态，不升级主系统）
- `g++`（支持 C++17）
- `cmake` >= 3.10
- `libeigen3-dev` >= 3.3

## 编译与运行

```bash
cmake -S . -B build
cmake --build build -j
./build/eigen_check
```

## 目录结构

```text
quadrotor-control/
├── CMakeLists.txt      # CMake 构建配置（已开启 compile_commands.json）
├── ROADMAP.md          # 冻结版个人时间表与每周打卡清单
├── README.md           # 仓库说明
└── src/
    └── eigen_check.cpp # CMake + Eigen 环境验证程序
```
