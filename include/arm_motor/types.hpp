#pragma once

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>

namespace arm_motor {

// 对外物理量统一采用 SI 单位。角度和转速换算函数集中在此处，避免不同驱动重复定义
// 且出现 360/60 等系数不一致。
constexpr double kPi = 3.14159265358979323846;
constexpr double deg_to_rad(double value) noexcept { return value * kPi / 180.0; }
constexpr double rad_to_deg(double value) noexcept { return value * 180.0 / kPi; }
constexpr double rpm_to_rad_s(double value) noexcept { return value * 2.0 * kPi / 60.0; }
constexpr double rad_s_to_rpm(double value) noexcept { return value * 60.0 / (2.0 * kPi); }

enum class MotorFamily : std::uint8_t { rmd, ze300 };
/** 位置目标的参考系。single_turn 只在协议本身支持时有效。 */
enum class PositionReference : std::uint8_t { absolute, relative, single_turn };

enum class Capability : std::uint32_t {
    torque = 1U << 0U,
    velocity = 1U << 1U,
    position = 1U << 2U,
    mit = 1U << 3U,
    brake = 1U << 4U,
    stop = 1U << 5U,
    broadcast = 1U << 6U,
    active_report = 1U << 7U,
};

using Capabilities = std::uint32_t;
constexpr Capabilities capability(Capability value) noexcept {
    return static_cast<Capabilities>(value);
}
constexpr bool has_capability(Capabilities values, Capability value) noexcept {
    return (values & capability(value)) != 0U;
}

struct CanFrame {
    /// 仅支持经典 CAN 11 位标准帧，因此有效范围为 0x000~0x7FF。
    std::uint32_t id{0};
    /// 有效载荷长度，经典 CAN 范围为 1~8。
    std::uint8_t dlc{0};
    /// 固定容量可确保实时发送时不需要 vector 或堆分配。
    std::array<std::uint8_t, 8> data{};
};

/**
 * @brief 同步事务的回复筛选条件。
 *
 * RMD 普通回复靠 0x240+ID 和命令字区分；ZE300 普通回复 ID 就是设备地址，
 * 更依赖命令字与 DLC。command/dlc 为负数表示不检查该字段，用于无命令字 MIT 回复。
 */
struct ReplyMatcher {
    std::uint32_t id{0};
    int command{-1};
    int dlc{-1};

    bool matches(const CanFrame& frame) const noexcept {
        return frame.id == id && (command < 0 || (frame.dlc > 0 && frame.data[0] == command)) &&
               (dlc < 0 || frame.dlc == dlc);
    }
};

enum StateField : std::uint32_t {
    state_position = 1U << 0U,
    state_velocity = 1U << 1U,
    state_torque = 1U << 2U,
    state_current = 1U << 3U,
    state_temperature = 1U << 4U,
    state_voltage = 1U << 5U,
    state_fault = 1U << 6U,
};

struct MotorState {
    // 并非每个协议回复都携带全部状态。例如 RMD 0x9C 没有多圈位置，ZE300 0xAE
    // 没有位置和速度。调用者必须结合 valid_fields 判断本次缓存中哪些字段可信。
    double position_rad{0.0};
    double velocity_rad_s{0.0};
    double torque_nm{0.0};
    double current_a{0.0};
    double temperature_c{0.0};
    double bus_voltage_v{0.0};
    std::uint32_t faults{0};
    std::uint32_t valid_fields{0};
    /// 每次合并新反馈后递增，可用于判断控制周期内是否收到新数据。
    std::uint64_t sequence{0};
    /// 最近一次缓存更新的单调时钟时间，不能转换为日历时间。
    std::chrono::steady_clock::time_point timestamp{};
};

/** MIT 五参数命令。RMD 与 ZE300 的编码范围不同，由具体电机对象负责校验。 */
struct MitCommand {
    double position_rad{0.0};
    double velocity_rad_s{0.0};
    double kp{0.0};
    double kd{0.0};
    double torque_ff_nm{0.0};
};

struct PositionCommand {
    double position_rad{0.0};
    // RMD 将该值编码到每个位置帧；ZE300 在同步位置命令前写入易失参数 B2。
    double max_velocity_rad_s{0.0};
    PositionReference reference{PositionReference::absolute};
};

} // namespace arm_motor
