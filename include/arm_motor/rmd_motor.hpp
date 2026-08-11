#pragma once

#include "arm_motor/can_bus.hpp"
#include "arm_motor/motor.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>

namespace arm_motor {

enum class RmdCommand : std::uint8_t {
    // 枚举值与 V4.4 手册 DATA[0] 完全一致，不使用连续编号推导命令字。
    function_control = 0x20, read_pid = 0x30, write_pid_ram = 0x31,
    write_pid_rom = 0x32, read_acceleration = 0x42, write_acceleration = 0x43,
    read_multi_turn_position = 0x60, read_multi_turn_raw_position = 0x61,
    read_encoder_offset = 0x62, write_encoder_offset = 0x63,
    write_current_position_zero = 0x64, operating_mode = 0x70,
    position_speed_feedforward = 0x72, position_torque_feedforward = 0x73,
    reset = 0x76, brake_release = 0x77, brake_lock = 0x78,
    motor_off = 0x80, motor_stop = 0x81, read_multi_turn_angle = 0x92,
    read_single_turn_angle = 0x94, read_status1 = 0x9A, read_status2 = 0x9C,
    read_status3 = 0x9D, torque_control = 0xA1, speed_control = 0xA2,
    absolute_position = 0xA4, single_turn_position = 0xA6,
    incremental_position = 0xA8, force_position = 0xA9,
    runtime = 0xB1, version = 0xB2, comm_timeout = 0xB3,
    baudrate = 0xB4, model = 0xB5, active_reply = 0xB6,
};

enum class RmdPidIndex : std::uint8_t {
    current_kp = 0x01, current_ki = 0x02, speed_kp = 0x04,
    speed_ki = 0x05, position_kp = 0x07, position_ki = 0x08, position_kd = 0x09,
};
enum class RmdAccelerationIndex : std::uint8_t {
    position_accel = 0, position_decel = 1, speed_accel = 2, speed_decel = 3,
};
enum class RmdFunction : std::uint8_t {
    clear_multi_turn = 1, can_id_filter = 2, error_send = 3,
    multi_turn_save = 4, set_can_id = 5, positive_position_limit = 6,
    negative_position_limit = 7, error_auto_recover = 8,
};
enum class RmdBaudrate : std::uint8_t { can_1m = 0, can_500k = 1, can_250k = 2 };

struct RmdStatus1 {
    // 0x9A：温度、电压、抱闸状态和错误标志。错误标志保持原始位图，避免丢失新固件位。
    std::int8_t motor_temperature_c{0};
    std::int8_t mos_temperature_c{0};
    bool brake_released{false};
    double voltage_v{0.0};
    std::uint16_t error_flags{0};
};
struct RmdStatus2 {
    // 0x9C 以及各闭环控制命令的共同反馈格式。
    std::int8_t temperature_c{0};
    double torque_current_a{0.0};
    double speed_rad_s{0.0};
    std::int16_t encoder{0};
};
struct RmdStatus3 {
    // 0x9D 三相电流反馈；协议分辨率均为 0.01 A/LSB。
    std::int8_t temperature_c{0};
    double phase_a_current_a{0.0};
    double phase_b_current_a{0.0};
    double phase_c_current_a{0.0};
};

/** RMD V4.4 CAN 协议实现。除统一 SI 接口外，完整保留协议维护与配置命令。 */
class RmdMotor final : public IMotor {
public:
    /**
     * @param bus 总线生命周期必须长于本对象。
     * @param id RMD CAN ID，协议有效范围 1~32。
     * @param peak_torque_nm 当前型号 MIT 12 位力矩字段的真实峰值范围，不能填写软件降额值。
     * @param timeout 普通同步指令等待回复的最长时间。
     */
    RmdMotor(CanBus& bus, std::uint8_t id, double peak_torque_nm,
             std::chrono::milliseconds timeout = std::chrono::milliseconds(20));
    ~RmdMotor() override;

    MotorFamily family() const noexcept override { return MotorFamily::rmd; }
    std::uint8_t id() const noexcept override { return id_; }
    Capabilities capabilities() const noexcept override;
    Result<MotorState> read_state() override;
    Result<void> disable(bool wait_reply = true) override;
    Result<MotorState> command_torque(double torque_nm) override;
    Result<MotorState> command_velocity(double velocity_rad_s) override;
    Result<MotorState> command_position(const PositionCommand& command) override;
    Result<MotorState> command_mit(const MitCommand& command) override;
    Result<void> send_mit_realtime(const MitCommand& command) noexcept override;
    Result<MotorState> latest_state() const override;

    /** 发送完整 8 字节普通命令并校验 0x240+ID、命令字和 DLC；用于协议诊断。 */
    Result<CanFrame> raw_command(RmdCommand command,
                                 const std::array<std::uint8_t, 7>& payload = {});

    // PID 与规划参数。RAM 写入掉电丢失；Persistent 方法会写入驱动器 ROM。
    Result<float> read_pid(RmdPidIndex index);
    Result<float> write_pid_ram(RmdPidIndex index, float value);
    /// 写 ROM 操作有擦写寿命限制，不应在周期控制中调用。
    Result<float> write_pid_persistent(RmdPidIndex index, float value);
    Result<std::uint32_t> read_acceleration(RmdAccelerationIndex index);
    Result<std::uint32_t> write_acceleration_persistent(RmdAccelerationIndex index,
                                                        std::uint32_t dps_s);

    // 编码器原始量保持手册 int32_t 语义；角度读取方法则转换为输出轴 rad。
    Result<std::int32_t> read_multi_turn_position();
    Result<std::int32_t> read_multi_turn_raw_position();
    Result<std::int32_t> read_encoder_offset();
    Result<void> set_encoder_zero_persistent(std::int32_t encoder_value);
    Result<std::int32_t> set_current_position_zero_persistent();
    Result<double> read_multi_turn_angle_rad();
    Result<double> read_single_turn_angle_rad();
    Result<RmdStatus1> read_status1();
    Result<RmdStatus2> read_status2();
    Result<RmdStatus3> read_status3();

    // 常规闭环控制。返回值沿用电机回复的 0x9C 等价状态结构，不代表目标已经到达。
    Result<void> stop();
    Result<RmdStatus2> torque_control_a(double current_a);
    Result<RmdStatus2> speed_control(double velocity_rad_s, std::uint8_t max_torque_percent = 100);
    Result<RmdStatus2> position_control(const PositionCommand& command);
    Result<RmdStatus2> force_position_control(double position_rad,
                                              std::uint8_t max_torque_percent,
                                              double max_velocity_rad_s);
    /// SF 协议的前馈量为 -128~127 的额定速度百分比，并非 rad/s。
    Result<RmdStatus2> position_speed_feedforward(double position_rad,
                                                  double speed_percent,
                                                  double max_velocity_rad_s);
    /// TF 协议的前馈量为 -128~127 的额定电流百分比，并非 N·m。
    Result<RmdStatus2> position_torque_feedforward(double position_rad,
                                                   double torque_percent,
                                                   double max_velocity_rad_s);

    // 系统与维护指令。复位、改 ID、波特率和 ROM 写入应在电机失能后单独执行。
    Result<std::uint8_t> read_operating_mode();
    Result<void> reset();
    /// 协议保留接口；本项目实际 RMD 型号没有抱闸能力。
    Result<void> release_brake();
    Result<void> lock_brake(bool wait_reply = true);
    Result<std::uint32_t> read_runtime_ms();
    Result<std::uint32_t> read_version();
    Result<void> set_comm_timeout_persistent(std::uint32_t timeout_ms);
    Result<void> set_baudrate_persistent(RmdBaudrate value);
    Result<std::string> read_model();
    Result<void> set_active_reply(RmdCommand command, bool enabled,
                                  std::uint16_t interval_10ms);
    Result<CanFrame> function_control(RmdFunction function, std::int32_t value = 0);
    Result<void> clear_multi_turn();
    Result<void> set_can_filter(bool enabled);
    Result<void> set_error_auto_send(bool enabled);
    Result<void> set_multi_turn_save(bool enabled);
    Result<void> set_can_id_persistent(std::uint8_t new_id);
    Result<void> set_position_limit_persistent(double angle_rad, bool positive);
    Result<void> set_error_auto_recover(bool enabled);

    /// 0x280 多电机广播只负责发送；各电机回复由订阅或上层单独收集。
    static Result<void> broadcast(CanBus& bus, RmdCommand command,
                                  const std::array<std::uint8_t, 7>& payload = {});
    /**
     * @brief 将五个 MIT 物理量压缩到固定 8 字节。
     *
     * 位宽依次为 16/12/12/12/12；位置、速度和力矩使用带偏移无符号量化，
     * Kp/Kd 使用从零开始的无符号量化。任何越界或非有限值都会拒绝编码。
     */
    static Result<std::array<std::uint8_t, 8>> encode_mit(const MitCommand& command,
                                                          double peak_torque_nm) noexcept;
    static Result<MotorState> decode_mit(const CanFrame& frame, double peak_torque_nm) noexcept;

private:
    Result<CanFrame> normal(RmdCommand command, const std::uint8_t* payload,
                            std::size_t size);
    Result<MotorState> state_from_status2(const RmdStatus2& status);
    Result<void> send_mit(const MitCommand& command, bool realtime) noexcept;
    void on_frame(const CanFrame& frame);
    void store_state(const MotorState& state);

    CanBus& bus_;
    std::uint8_t id_;
    double peak_torque_nm_;
    std::chrono::milliseconds timeout_;
    std::uint64_t subscription_{0};
    mutable std::mutex state_mutex_;
    MotorState state_{};
};

} // namespace arm_motor
