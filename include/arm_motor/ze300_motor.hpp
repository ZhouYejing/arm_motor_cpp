#pragma once

#include "arm_motor/can_bus.hpp"
#include "arm_motor/motor.hpp"

#include <chrono>
#include <cstdint>
#include <mutex>

namespace arm_motor {

enum class Ze300Command : std::uint8_t {
    // 与 3.09b0 手册命令码逐项对应；控制命令和同值读取命令仍保留为不同枚举项。
    restart = 0x00, version = 0xA0, q_current = 0xA1, velocity = 0xA2,
    position = 0xA3, telemetry = 0xA4, status = 0xAE, clear_fault = 0xAF,
    motor_parameters = 0xB0, set_zero = 0xB1, position_max_velocity = 0xB2,
    position_velocity_max_current = 0xB3, current_slope = 0xB4,
    velocity_acceleration = 0xB5, position_kp = 0xB6, position_ki = 0xB7,
    velocity_kp = 0xB8, velocity_ki = 0xB9, device_address = 0xBA,
    control_current = 0xC0, control_velocity = 0xC1,
    control_absolute_position = 0xC2, control_relative_position = 0xC3,
    return_home = 0xC4, comm_timeout = 0xCD, brake = 0xCE, disable = 0xCF,
    trapezoid_acceleration = 0xD0, trapezoid_deceleration = 0xD1,
    filter_bandwidth = 0xD5, filter_inertia = 0xD6,
    filter_feedforward_current = 0xD7, control_trapezoid = 0xDA,
    control_filtered_position = 0xDC, mit_limits = 0xF0, mit_state = 0xF1,
};

enum class Ze300Parameter : std::uint8_t {
    position_max_velocity = 0xB2, position_velocity_max_current = 0xB3,
    current_slope = 0xB4, velocity_acceleration = 0xB5,
    position_kp = 0xB6, position_ki = 0xB7, velocity_kp = 0xB8,
    velocity_ki = 0xB9, trapezoid_acceleration = 0xD0,
    trapezoid_deceleration = 0xD1, filter_bandwidth = 0xD5,
    filter_inertia = 0xD6, filter_feedforward_current = 0xD7,
};

enum class ZeRunMode : std::uint8_t { disabled = 0, current = 1, velocity = 2, position = 3, mit = 4 };
enum class ZeBrakeState : std::uint8_t { open = 0, closed = 1, read = 0xFF };

struct ZeVersion { std::uint16_t boot{0}, application{0}, hardware{0}; std::uint8_t protocol{0}; };
struct ZePosition {
    // 单圈位置为 uint16_t，总位置为 int32_t；两者均以 16384 count/rev 换算。
    std::uint16_t single_turn_count{0};
    std::int32_t total_count{0};
    double single_turn_rad() const noexcept;
    double total_rad() const noexcept;
};
struct ZeTelemetry {
    std::uint8_t temperature_c{0};
    double q_current_a{0.0};
    double velocity_rad_s{0.0};
    double single_turn_rad{0.0};
};
struct ZeStatus {
    double bus_voltage_v{0.0};
    double bus_current_a{0.0};
    std::uint8_t temperature_c{0};
    ZeRunMode run_mode{ZeRunMode::disabled};
    std::uint8_t faults{0};
};
struct ZeMotorParameters {
    // 3.09b0 只定义中间 float32 力矩常数。前后保留字节仍暴露，便于诊断旧固件。
    double torque_constant_nm_per_a{0.0};
    std::uint8_t reserved_before{0};
    std::uint8_t reserved_after{0};
};
struct ZeCommTimeout { bool enabled{false}; std::uint16_t timeout_ms{0}; std::uint8_t actions{0}; };
/** F0 保存在驱动板中的 MIT 对称编码上限，不是机械臂软件安全限值。 */
struct ZeMitLimits { double position_rad{0.0}; double velocity_rad_s{0.0}; double torque_nm{0.0}; };

/** ZE300 自定义 CAN 3.09b0 完整实现。普通回复 ID 为设备地址，MIT 反馈命令为 0xF1。 */
class Ze300Motor final : public IMotor {
public:
    /**
     * @param bus 总线生命周期必须长于本对象。
     * @param address 普通设备地址 1~254；0 和 255 是协议特殊地址，不能构造单电机对象。
     * @param timeout 普通同步请求超时。设置原点等耗时操作可由调用方构造时适当加大。
     */
    Ze300Motor(CanBus& bus, std::uint8_t address,
               std::chrono::milliseconds timeout = std::chrono::milliseconds(20));
    ~Ze300Motor() override;

    MotorFamily family() const noexcept override { return MotorFamily::ze300; }
    std::uint8_t id() const noexcept override { return address_; }
    Capabilities capabilities() const noexcept override;
    Result<MotorState> read_state() override;
    Result<void> disable(bool wait_reply = true) override;
    Result<MotorState> command_torque(double torque_nm) override;
    Result<MotorState> command_velocity(double velocity_rad_s) override;
    Result<MotorState> command_position(const PositionCommand& command) override;
    Result<MotorState> command_mit(const MitCommand& command) override;
    Result<void> send_mit_realtime(const MitCommand& command) noexcept override;
    Result<MotorState> latest_state() const override;

    /**
     * @brief 发送 ZE300 普通请求。
     *
     * 请求 ID 为 0x100|address，应答 ID 为 address；载荷首字节为命令码。
     * expected_dlc<0 时不检查长度，仅推荐诊断未知固件时使用。
     */
    Result<CanFrame> raw_request(Ze300Command command, const std::uint8_t* payload = nullptr,
                                 std::size_t size = 0, int expected_dlc = -1);

    // 只读诊断。读取函数不会改变运行模式，也不会执行持久化写入。
    Result<void> restart();
    Result<ZeVersion> read_version();
    Result<double> read_q_current_a();
    Result<double> read_velocity_rad_s();
    Result<ZePosition> read_position();
    Result<ZeTelemetry> read_telemetry();
    Result<ZeStatus> read_status();
    Result<std::uint8_t> clear_faults();
    Result<ZeMotorParameters> read_motor_parameters();
    Result<std::uint16_t> set_current_position_zero_persistent();

    // B2~B9、D0/D1、D5~D7 共用一套严格的类型和比例因子表。
    // write_parameter 写易失 RAM；设备掉电后恢复固件原值。
    Result<double> read_parameter(Ze300Parameter parameter);
    Result<double> write_parameter(Ze300Parameter parameter, double value);
    Result<std::uint8_t> read_device_address();
    Result<void> set_device_address_persistent(std::uint8_t address);

    // 常规运动控制返回电机应答时的实时量，不负责等待机械运动到达目标。
    Result<double> control_current_a(double current_a);
    Result<double> control_velocity(double velocity_rad_s);
    Result<ZePosition> control_position(double position_rad, PositionReference reference);
    Result<ZePosition> return_home();
    Result<ZeCommTimeout> read_comm_timeout();
    Result<ZeCommTimeout> set_comm_timeout(ZeCommTimeout config);
    Result<ZeBrakeState> read_brake_state();
    Result<ZeBrakeState> set_brake_state(ZeBrakeState state);

    // DA/DC 的首个参数字节区分绝对(0)和相对(1)位置，位置本体仍为 int32 count。
    Result<ZePosition> control_trapezoid(double position_rad, PositionReference reference);
    Result<ZePosition> control_filtered_position(double position_rad, PositionReference reference);
    Result<ZeMitLimits> read_mit_limits();
    /// MIT 编码范围写入驱动板并掉电保存，必须由上层明确确认后调用。
    Result<ZeMitLimits> set_mit_limits_persistent(ZeMitLimits limits);
    Result<MotorState> read_mit_state();

    static Result<std::array<std::uint8_t, 8>> encode_mit(const MitCommand& command,
                                                          ZeMitLimits limits) noexcept;
    /// 解码 F1 的 16/12/12 位位置、速度、力矩字段及状态位。
    static Result<MotorState> decode_mit(const CanFrame& frame, ZeMitLimits limits) noexcept;

private:
    Result<void> send_mit(const MitCommand& command, bool realtime) noexcept;
    Result<MotorState> state_from_status(const ZeStatus& status);
    void on_frame(const CanFrame& frame);
    void store_state(const MotorState& state);

    CanBus& bus_;
    std::uint8_t address_;
    std::chrono::milliseconds timeout_;
    std::uint64_t subscription_{0};
    ZeMitLimits mit_limits_{};
    double torque_constant_nm_per_a_{0.0};
    mutable std::mutex state_mutex_;
    MotorState state_{};
};

} // namespace arm_motor
