# CAN 协议覆盖表

## RMD V4.4

| 命令 | C++ API |
|---|---|
| 0x20 功能控制及 8 个子功能 | `function_control()`、`clear_multi_turn()`、CAN ID/滤波/主动故障/多圈保存/角度限制/自动恢复方法 |
| 0x30/31/32 PID | `read_pid()`、`write_pid_ram()`、`write_pid_persistent()` |
| 0x42/43 加减速度 | `read_acceleration()`、`write_acceleration_persistent()` |
| 0x60/61/62/63/64 编码器与零点 | 对应 `read_*`、`set_*_persistent()` 方法 |
| 0x70/72/73/76/77/78 系统与前馈 | 运行模式、SF/TF、复位、抱闸方法 |
| 0x80/81 关闭与停止 | `disable()`、`stop()` |
| 0x92/94/9A/9C/9D 角度与状态 | 对应强类型读取方法 |
| 0xA1/A2/A4/A6/A8/A9 闭环控制 | 电流、速度、绝对/单圈/增量/力控位置方法 |
| 0xB1/B2/B3/B4/B5/B6 | 运行时间、版本、超时、波特率、型号、主动回复方法 |
| 0x280 多电机 | `broadcast()` |
| 0x400+ID MIT | `command_mit()`、`send_mit_realtime()`、`encode_mit()`、`decode_mit()` |

RMD 手册中的 RS485 章节不属于 CAN 驱动库。抱闸命令保留，但当前项目电机型号不声明抱闸能力。

## ZE300 3.09b0

| 命令 | C++ API |
|---|---|
| 0x00 | `restart()` |
| 0xA0/A1/A2/A3/A4/AE/AF | 版本、电流、速度、位置、遥测、状态、清故障读取方法 |
| 0xB0/B1 | `read_motor_parameters()`、`set_current_position_zero_persistent()` |
| 0xB2—B9、D0/D1/D5/D6/D7 | `read_parameter()`、`write_parameter()` 与 `Ze300Parameter` |
| 0xBA | 地址读取和 `set_device_address_persistent()` |
| 0xC0/C1/C2/C3/C4 | 电流、速度、绝对/相对位置和回原点方法 |
| 0xCD/CE/CF | 通信超时、抱闸输出、失能方法 |
| 0xDA/DC | `control_trapezoid()`、`control_filtered_position()` |
| 0xF0/F1、0x5xx MIT | MIT 限值、状态和同步/实时控制方法 |

`raw_command()`/`raw_request()` 同时允许诊断程序获取完整原始回复，但类型化接口始终严格校验
协议长度、范围和有限数值。
