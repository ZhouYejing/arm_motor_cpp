# arm_motor_cpp

面向 Linux SocketCAN 的 C++17 电机底层驱动库，支持 RMD V4.4 与 ZE300
3.09b0。库只负责 CAN 通信、协议编解码和电机底层命令，不包含机械臂轨迹规划或关节控制器。

## 特性

- `CanBus` 独占一个非阻塞 SocketCAN socket，由单接收线程统一匹配同步回复和主动上报。
- `IMotor` 使用 rad、rad/s、N·m、A 等 SI 单位统一两类电机的常用控制。
- `RmdMotor`、`Ze300Motor` 保留各自协议的全部 CAN 指令及类型化返回值。
- `Result<T>` 返回明确错误，不依赖异常；MIT 实时发送路径不等待回复、不动态分配。
- 持久参数写入方法包含 `Persistent` 后缀，普通初始化不会自动写入 ROM。

## 构建

本项目支持 Linux x86-64 和 NVIDIA Jetson Orin（AArch64/ARM64）。构建目录中的
`CMakeCache.txt` 含有主机架构、编译器和源码绝对路径，因此将源码复制到另一台设备时，
不要复制或复用原来的 `build` 目录。

### x86-64 本机构建

在普通 x86-64 Linux 开发机上执行：

```bash
cd arm_motor_cpp
cmake -S . -B build-x86_64 \
  -DCMAKE_BUILD_TYPE=Release \
  -DARM_MOTOR_BUILD_EXAMPLES=ON \
  -DARM_MOTOR_BUILD_TESTS=ON
cmake --build build-x86_64 -j"$(nproc)"
ctest --test-dir build-x86_64 --output-on-failure
```

静态库位于 `build-x86_64/libarm_motor.a`，例程位于
`build-x86_64/examples/`。

### Jetson Orin（AArch64）原生构建

推荐将不含构建目录的源码复制到 Jetson，并在 Jetson 上原生编译。这样生成的程序会自动
匹配 JetPack 所使用的 glibc 和 libstdc++ 版本：

```bash
cd /home/ubuntu/zyj_ws/arm_motor_cpp  # 按实际源码路径修改
cmake -S . -B build-orin \
  -DCMAKE_BUILD_TYPE=Release \
  -DARM_MOTOR_BUILD_EXAMPLES=ON \
  -DARM_MOTOR_BUILD_TESTS=ON
cmake --build build-orin -j"$(nproc)"
ctest --test-dir build-orin --output-on-failure
file build-orin/examples/rmd_read_status1
```

`file` 的输出应包含 `ARM aarch64`。静态库位于
`build-orin/libarm_motor.a`，例程位于 `build-orin/examples/`。

若上传的源码中已经带有其他设备生成的 `build` 目录，请直接使用上述新的
`build-orin` 目录；不要在 Jetson 上继续执行旧 `build/Makefile`。

### 一键同步到 Jetson

仓库内提供了源码镜像同步脚本，目标固定为
`ubuntu@10.23.0.78:~/zyj_ws/arm_motor_cpp/`。建议先预检，再执行同步、Jetson 原生编译和测试：

```bash
./tools/sync_to_jetson.sh --dry-run
./tools/sync_to_jetson.sh
```

脚本不会上传 `.git`、`build*`、`cmake-build-*` 及常见编译产物。正式同步使用
`--delete --delete-excluded`，因此会删除目标目录内本地不存在的旧文件和目标设备上已有的
编译目录，然后重新生成 `build-orin`、并行编译并运行测试。若只需要同步，可执行
`./tools/sync_to_jetson.sh --sync-only`。脚本在一次运行中复用 SSH 连接，通常只询问一次密码；
如需完全免输入运行，请为目标设备配置 SSH 公钥认证，不要把密码写入脚本。

如需安装到当前设备的系统目录，在对应的构建目录执行：

```bash
sudo cmake --install build-x86_64  # x86-64
sudo cmake --install build-orin    # Jetson Orin
```

本项目只有 C++17 标准库、pthread 和 Linux SocketCAN 运行时依赖。CAN 接口由管理员配置，
驱动库不会执行 `sudo`：

```bash
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```

## API 分层

```cpp
#include <arm_motor/arm_motor.hpp>

auto opened = arm_motor::CanBus::open("can0");
if (!opened) { /* 处理 opened.error() */ }
auto bus = std::move(opened).value();

arm_motor::RmdMotor rmd(*bus, 1, 120.0); // 第三个参数是 MIT 协议峰值扭矩
auto state = rmd.read_state();
auto feedback = rmd.command_position({arm_motor::deg_to_rad(5.0),
                                      arm_motor::deg_to_rad(10.0),
                                      arm_motor::PositionReference::absolute});
```

`IMotor` 只包含两类电机共同具备的状态、失能、力矩、速度、位置和 MIT 操作。ZE300 的同步
位置接口会先把命令中的最大速度写入易失 RAM 参数 B2；RMD 则把该限制直接编码进位置帧。PID、编码器、
梯形位置、滤波位置、主动回复等功能从具体的 `RmdMotor` 或 `Ze300Motor` 调用。

同步命令会等待匹配回复，适用于状态和配置。500Hz 控制应先完成全部初始化，然后只调用
`send_mit_realtime()`；反馈由接收线程更新，可通过 `latest_state()` 读取。若 Linux TX 队列已满，
实时接口立即返回 `ErrorCode::would_block`，不会阻塞控制线程。

## 例程

每个核心命令对应独立程序，默认参数格式为 `<can接口> <ID>`。RMD 例程第三个参数为峰值扭矩；
运动例程的后续参数使用度或度每秒，并要求输入 `RUN`。以下以 Jetson 的 `build-orin`
为例；x86-64 本机构建时将其替换为 `build-x86_64`。

```bash
./build-orin/examples/rmd_read_status1 can0 1 120
./build-orin/examples/rmd_position_control can0 1 120 5
./build-orin/examples/ze300_read_status can0 1
./build-orin/examples/ze300_position_control can0 1 5
./build-orin/examples/realtime_500hz rmd can0 1 60 120
./build-orin/examples/rmd_mit_hold_position can0 1 120 10 0.5 0
./build-orin/examples/ze300_mit_hold_position can0 1 10 0.5 0
./build-orin/examples/rmd_mit_sine_position can0 1 120 5 4 10 0.5 0
./build-orin/examples/ze300_mit_sine_position can0 1 5 4 10 0.5 0
```

两个 `mit_hold_position` 例程在启动时读取当前位置，以 500Hz 固定下发该位置及命令行给定的
`Kp`、`Kd`、`tau_ff`，并以 10Hz 打印位置误差、反馈速度、MIT 控制律计算的期望力矩、
反馈实际力矩以及两者差值。
按 `Ctrl-C` 退出；例程随后发送失能命令。该测试使用固定前馈力矩，不会自动补偿变化负载。

两个 `mit_sine_position` 例程从零增益MIT反馈得到初始位置，以给定振幅和周期生成500Hz
正弦位置/速度目标；首周期使用平滑包络逐步建立振幅。程序以10Hz打印位置、速度、跟踪误差、
理论期望力矩、反馈实际力矩和力矩差，并在反馈超时、设备故障或连续发送失败时失能退出。

所有运动例程在退出时发送失能指令，但软件保护不能替代物理急停。实际使用的 RMD 型号没有
抱闸，因此 `capabilities()` 不报告抱闸能力；V4.4 的 0x77/0x78 方法仍按要求保留。

完整命令覆盖见 [docs/protocol_coverage.md](docs/protocol_coverage.md)。
