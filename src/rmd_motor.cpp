#include "arm_motor/rmd_motor.hpp"

#include "protocol_utils.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace arm_motor {
namespace {
constexpr std::uint32_t kSendBase = 0x140;
constexpr std::uint32_t kReplyBase = 0x240;
constexpr std::uint32_t kMitSendBase = 0x400;
constexpr std::uint32_t kMitReplyBase = 0x500;
constexpr std::uint32_t kBroadcastId = 0x280;

// RMD 普通命令、普通回复和 MIT 使用三个互不相同的 ID 区间。这里集中定义，
// 后续改 ID 时只叠加电机 ID，避免在各方法中散落魔法数字。

Error protocol_error(std::uint8_t command) { return {ErrorCode::protocol_error, 0, 0, command}; }

Result<RmdStatus2> decode_status2_frame(const CanFrame& frame, std::uint8_t expected) {
    // 0x9C、A1、A2、A4、A6、A8、A9、72、73 的回复载荷布局相同，
    // 但 DATA[0] 会回显各自命令字，因此 expected 仍需逐调用校验。
    if (frame.dlc != 8U || frame.data[0] != expected) return protocol_error(expected);
    RmdStatus2 value{};
    value.temperature_c = static_cast<std::int8_t>(frame.data[1]);
    value.torque_current_a = detail::load_le<std::int16_t>(&frame.data[2]) * 0.01;
    value.speed_rad_s = deg_to_rad(detail::load_le<std::int16_t>(&frame.data[4]));
    value.encoder = detail::load_le<std::int16_t>(&frame.data[6]);
    return value;
}

bool valid_id(std::uint8_t id) noexcept { return id >= 1U && id <= 32U; }
}

RmdMotor::RmdMotor(CanBus& bus, std::uint8_t id, double peak_torque_nm,
                   std::chrono::milliseconds timeout)
    : bus_(bus), id_(id), peak_torque_nm_(peak_torque_nm), timeout_(timeout) {
    // 在构造阶段订阅、析构阶段取消。CanBus 保证 unsubscribe 返回后不会再调用 this。
    subscription_ = bus_.subscribe([this](const CanFrame& frame) { on_frame(frame); });
}

RmdMotor::~RmdMotor() { bus_.unsubscribe(subscription_); }

Capabilities RmdMotor::capabilities() const noexcept {
    // 当前项目使用的 RMD 无抱闸，协议方法仍保留在族专用 API 中。
    return capability(Capability::torque) | capability(Capability::velocity) |
           capability(Capability::position) | capability(Capability::mit) |
           capability(Capability::stop) | capability(Capability::broadcast) |
           capability(Capability::active_report);
}

Result<CanFrame> RmdMotor::normal(RmdCommand command, const std::uint8_t* payload,
                                  std::size_t size) {
    if (!valid_id(id_) || !detail::finite(peak_torque_nm_) || peak_torque_nm_ <= 0.0 || size > 7U) {
        return Error{ErrorCode::invalid_argument};
    }
    // V4.4 普通 CAN 指令固定 DLC=8。未使用字节必须补 0，不能按 payload 实际长度发送，
    // 否则部分固件会直接忽略该帧。
    CanFrame frame{};
    frame.id = kSendBase + id_;
    frame.dlc = 8;
    frame.data[0] = static_cast<std::uint8_t>(command);
    if (payload != nullptr) std::copy(payload, payload + size, frame.data.begin() + 1);
    return bus_.transact(frame, {kReplyBase + id_, frame.data[0], 8}, timeout_);
}

Result<CanFrame> RmdMotor::raw_command(RmdCommand command,
                                       const std::array<std::uint8_t, 7>& payload) {
    return normal(command, payload.data(), payload.size());
}

Result<float> RmdMotor::read_pid(RmdPidIndex index) {
    const std::uint8_t payload[]{static_cast<std::uint8_t>(index)};
    auto reply = normal(RmdCommand::read_pid, payload, sizeof(payload));
    if (!reply) return reply.error();
    return detail::load_le<float>(&reply.value().data[4]);
}

static Result<float> write_pid_impl(RmdMotor& motor, RmdCommand command,
                                    RmdPidIndex index, float value) {
    if (!std::isfinite(value)) return Error{ErrorCode::invalid_argument};
    std::array<std::uint8_t, 7> payload{};
    payload[0] = static_cast<std::uint8_t>(index);
    // DATA[1] 是 PID 索引，DATA[2:3] 保留，float32 从 DATA[4] 开始按小端存放。
    detail::store_le<float>(&payload[3], value);
    auto reply = motor.raw_command(command, payload);
    if (!reply) return reply.error();
    return detail::load_le<float>(&reply.value().data[4]);
}

Result<float> RmdMotor::write_pid_ram(RmdPidIndex index, float value) {
    return write_pid_impl(*this, RmdCommand::write_pid_ram, index, value);
}
Result<float> RmdMotor::write_pid_persistent(RmdPidIndex index, float value) {
    return write_pid_impl(*this, RmdCommand::write_pid_rom, index, value);
}

Result<std::uint32_t> RmdMotor::read_acceleration(RmdAccelerationIndex index) {
    const std::uint8_t payload[]{static_cast<std::uint8_t>(index)};
    auto reply = normal(RmdCommand::read_acceleration, payload, sizeof(payload));
    if (!reply) return reply.error();
    return detail::load_le<std::uint32_t>(&reply.value().data[4]);
}

Result<std::uint32_t> RmdMotor::write_acceleration_persistent(RmdAccelerationIndex index,
                                                              std::uint32_t dps_s) {
    // 手册明确限制 100~60000 dps/s。这里拒绝越界而不做 clamp，防止配置错误
    // 被悄悄写入 ROM 后长期保留。
    if (dps_s < 100U || dps_s > 60000U) return Error{ErrorCode::out_of_range};
    std::array<std::uint8_t, 7> payload{};
    payload[0] = static_cast<std::uint8_t>(index);
    detail::store_le<std::uint32_t>(&payload[3], dps_s);
    auto reply = raw_command(RmdCommand::write_acceleration, payload);
    if (!reply) return reply.error();
    return detail::load_le<std::uint32_t>(&reply.value().data[4]);
}

static Result<std::int32_t> read_i32(RmdMotor& motor, RmdCommand command) {
    auto reply = motor.raw_command(command);
    if (!reply) return reply.error();
    return detail::load_le<std::int32_t>(&reply.value().data[4]);
}
Result<std::int32_t> RmdMotor::read_multi_turn_position() {
    return read_i32(*this, RmdCommand::read_multi_turn_position);
}
Result<std::int32_t> RmdMotor::read_multi_turn_raw_position() {
    return read_i32(*this, RmdCommand::read_multi_turn_raw_position);
}
Result<std::int32_t> RmdMotor::read_encoder_offset() {
    return read_i32(*this, RmdCommand::read_encoder_offset);
}

Result<void> RmdMotor::set_encoder_zero_persistent(std::int32_t encoder_value) {
    std::array<std::uint8_t, 7> payload{};
    detail::store_le<std::int32_t>(&payload[3], encoder_value);
    auto reply = raw_command(RmdCommand::write_encoder_offset, payload);
    if (!reply) return reply.error();
    return {};
}

Result<std::int32_t> RmdMotor::set_current_position_zero_persistent() {
    return read_i32(*this, RmdCommand::write_current_position_zero);
}

Result<double> RmdMotor::read_multi_turn_angle_rad() {
    auto result = read_i32(*this, RmdCommand::read_multi_turn_angle);
    if (!result) return result.error();
    return deg_to_rad(result.value() * 0.01);
}
Result<double> RmdMotor::read_single_turn_angle_rad() {
    auto result = read_i32(*this, RmdCommand::read_single_turn_angle);
    if (!result) return result.error();
    return deg_to_rad(result.value() * 0.01);
}

Result<RmdStatus1> RmdMotor::read_status1() {
    auto reply = raw_command(RmdCommand::read_status1);
    if (!reply) return reply.error();
    const auto& data = reply.value().data;
    RmdStatus1 value{};
    value.motor_temperature_c = static_cast<std::int8_t>(data[1]);
    value.mos_temperature_c = static_cast<std::int8_t>(data[2]);
    value.brake_released = data[3] != 0U;
    value.voltage_v = detail::load_le<std::uint16_t>(&data[4]) * 0.1;
    value.error_flags = detail::load_le<std::uint16_t>(&data[6]);
    MotorState state{};
    state.temperature_c = value.motor_temperature_c;
    state.bus_voltage_v = value.voltage_v;
    state.faults = value.error_flags;
    state.valid_fields = state_temperature | state_voltage | state_fault;
    store_state(state);
    return value;
}

Result<RmdStatus2> RmdMotor::read_status2() {
    auto reply = raw_command(RmdCommand::read_status2);
    if (!reply) return reply.error();
    auto status = decode_status2_frame(reply.value(), static_cast<std::uint8_t>(RmdCommand::read_status2));
    if (status) state_from_status2(status.value());
    return status;
}

Result<RmdStatus3> RmdMotor::read_status3() {
    auto reply = raw_command(RmdCommand::read_status3);
    if (!reply) return reply.error();
    const auto& data = reply.value().data;
    RmdStatus3 value{};
    value.temperature_c = static_cast<std::int8_t>(data[1]);
    value.phase_a_current_a = detail::load_le<std::int16_t>(&data[2]) * 0.01;
    value.phase_b_current_a = detail::load_le<std::int16_t>(&data[4]) * 0.01;
    value.phase_c_current_a = detail::load_le<std::int16_t>(&data[6]) * 0.01;
    return value;
}

Result<void> RmdMotor::disable(bool wait_reply) {
    if (wait_reply) {
        auto reply = raw_command(RmdCommand::motor_off);
        if (!reply) return reply.error();
        return {};
    }
    CanFrame frame{kSendBase + id_, 8, {}};
    frame.data[0] = static_cast<std::uint8_t>(RmdCommand::motor_off);
    return bus_.send(frame);
}

Result<void> RmdMotor::stop() {
    auto reply = raw_command(RmdCommand::motor_stop);
    if (!reply) return reply.error();
    return {};
}

Result<RmdStatus2> RmdMotor::torque_control_a(double current_a) {
    if (!detail::finite(current_a)) return Error{ErrorCode::invalid_argument};
    const auto raw = std::llround(current_a * 100.0);
    if (raw < std::numeric_limits<std::int16_t>::min() || raw > std::numeric_limits<std::int16_t>::max()) {
        return Error{ErrorCode::out_of_range};
    }
    std::array<std::uint8_t, 7> payload{};
    detail::store_le<std::int16_t>(&payload[3], static_cast<std::int16_t>(raw));
    auto reply = raw_command(RmdCommand::torque_control, payload);
    if (!reply) return reply.error();
    auto value = decode_status2_frame(reply.value(), static_cast<std::uint8_t>(RmdCommand::torque_control));
    if (value) state_from_status2(value.value());
    return value;
}

Result<RmdStatus2> RmdMotor::speed_control(double velocity_rad_s, std::uint8_t max_torque_percent) {
    if (!detail::finite(velocity_rad_s) || max_torque_percent > 100U) return Error{ErrorCode::out_of_range};
    const auto raw = std::llround(rad_to_deg(velocity_rad_s) * 100.0);
    if (raw < std::numeric_limits<std::int32_t>::min() || raw > std::numeric_limits<std::int32_t>::max()) {
        return Error{ErrorCode::out_of_range};
    }
    std::array<std::uint8_t, 7> payload{};
    payload[0] = max_torque_percent;
    detail::store_le<std::int32_t>(&payload[3], static_cast<std::int32_t>(raw));
    auto reply = raw_command(RmdCommand::speed_control, payload);
    if (!reply) return reply.error();
    auto value = decode_status2_frame(reply.value(), static_cast<std::uint8_t>(RmdCommand::speed_control));
    if (value) state_from_status2(value.value());
    return value;
}

Result<RmdStatus2> RmdMotor::position_control(const PositionCommand& command) {
    if (!detail::finite(command.position_rad) || !detail::finite(command.max_velocity_rad_s) ||
        command.max_velocity_rad_s <= 0.0) return Error{ErrorCode::invalid_argument};
    // 常规位置帧使用 dps 和 0.01 degree，而统一接口使用 rad/s 和 rad。
    // llround 与 Python 参考实现一致，避免简单截断造成固定方向的量化偏差。
    const auto speed = std::llround(rad_to_deg(command.max_velocity_rad_s));
    const auto angle = std::llround(rad_to_deg(command.position_rad) * 100.0);
    if (speed < 1 || speed > 0xFFFF || angle < std::numeric_limits<std::int32_t>::min() ||
        angle > std::numeric_limits<std::int32_t>::max()) return Error{ErrorCode::out_of_range};
    std::array<std::uint8_t, 7> payload{};
    RmdCommand code = RmdCommand::absolute_position;
    if (command.reference == PositionReference::relative) code = RmdCommand::incremental_position;
    if (command.reference == PositionReference::single_turn) {
        code = RmdCommand::single_turn_position;
        // C++ 负数取模仍可能为负，因此执行两次修正，把任意角度归一化到 [0,35999]。
        const auto normalized = static_cast<std::uint16_t>((angle % 36000 + 36000) % 36000);
        detail::store_le<std::uint16_t>(&payload[1], static_cast<std::uint16_t>(speed));
        detail::store_le<std::uint16_t>(&payload[3], normalized);
    } else {
        detail::store_le<std::uint16_t>(&payload[1], static_cast<std::uint16_t>(speed));
        detail::store_le<std::int32_t>(&payload[3], static_cast<std::int32_t>(angle));
    }
    auto reply = raw_command(code, payload);
    if (!reply) return reply.error();
    auto value = decode_status2_frame(reply.value(), static_cast<std::uint8_t>(code));
    if (value) state_from_status2(value.value());
    return value;
}

Result<RmdStatus2> RmdMotor::force_position_control(double position_rad,
                                                    std::uint8_t max_torque_percent,
                                                    double max_velocity_rad_s) {
    if (max_torque_percent > 100U || !detail::finite(position_rad) ||
        !detail::finite(max_velocity_rad_s)) return Error{ErrorCode::out_of_range};
    const auto speed = std::llround(rad_to_deg(max_velocity_rad_s));
    const auto angle = std::llround(rad_to_deg(position_rad) * 100.0);
    if (speed < 1 || speed > 0xFFFF || angle < INT32_MIN || angle > INT32_MAX) {
        return Error{ErrorCode::out_of_range};
    }
    std::array<std::uint8_t, 7> payload{};
    payload[0] = max_torque_percent;
    detail::store_le<std::uint16_t>(&payload[1], static_cast<std::uint16_t>(speed));
    detail::store_le<std::int32_t>(&payload[3], static_cast<std::int32_t>(angle));
    auto reply = raw_command(RmdCommand::force_position, payload);
    if (!reply) return reply.error();
    return decode_status2_frame(reply.value(), static_cast<std::uint8_t>(RmdCommand::force_position));
}

static Result<RmdStatus2> feedforward(RmdMotor& motor, RmdCommand code, double position_rad,
                                     double feedforward_percent, double max_velocity_rad_s) {
    if (!detail::finite(feedforward_percent) || feedforward_percent < -128.0 || feedforward_percent > 127.0) {
        return Error{ErrorCode::out_of_range};
    }
    const auto speed = std::llround(rad_to_deg(max_velocity_rad_s));
    const auto angle = std::llround(rad_to_deg(position_rad) * 100.0);
    if (speed < 1 || speed > 0xFFFF || angle < INT32_MIN || angle > INT32_MAX) {
        return Error{ErrorCode::out_of_range};
    }
    std::array<std::uint8_t, 7> payload{};
    payload[0] = static_cast<std::uint8_t>(static_cast<std::int8_t>(std::llround(feedforward_percent)));
    detail::store_le<std::uint16_t>(&payload[1], static_cast<std::uint16_t>(speed));
    detail::store_le<std::int32_t>(&payload[3], static_cast<std::int32_t>(angle));
    auto reply = motor.raw_command(code, payload);
    if (!reply) return reply.error();
    return decode_status2_frame(reply.value(), static_cast<std::uint8_t>(code));
}

Result<RmdStatus2> RmdMotor::position_speed_feedforward(double position_rad,
                                                        double speed_percent,
                                                        double max_velocity_rad_s) {
    return feedforward(*this, RmdCommand::position_speed_feedforward, position_rad,
                       speed_percent, max_velocity_rad_s);
}
Result<RmdStatus2> RmdMotor::position_torque_feedforward(double position_rad,
                                                         double torque_percent,
                                                         double max_velocity_rad_s) {
    return feedforward(*this, RmdCommand::position_torque_feedforward, position_rad,
                       torque_percent, max_velocity_rad_s);
}

Result<std::uint8_t> RmdMotor::read_operating_mode() {
    auto reply = raw_command(RmdCommand::operating_mode);
    if (!reply) return reply.error();
    return reply.value().data[7];
}

Result<void> RmdMotor::reset() {
    CanFrame frame{kSendBase + id_, 8, {}};
    frame.data[0] = static_cast<std::uint8_t>(RmdCommand::reset);
    return bus_.send(frame);
}
Result<void> RmdMotor::release_brake() {
    auto reply = raw_command(RmdCommand::brake_release);
    if (!reply) return reply.error();
    return {};
}
Result<void> RmdMotor::lock_brake(bool wait_reply) {
    if (wait_reply) {
        auto reply = raw_command(RmdCommand::brake_lock);
        if (!reply) return reply.error();
        return {};
    }
    CanFrame frame{kSendBase + id_, 8, {}};
    frame.data[0] = static_cast<std::uint8_t>(RmdCommand::brake_lock);
    return bus_.send(frame);
}
Result<std::uint32_t> RmdMotor::read_runtime_ms() {
    auto reply = raw_command(RmdCommand::runtime);
    if (!reply) return reply.error();
    return detail::load_le<std::uint32_t>(&reply.value().data[4]);
}
Result<std::uint32_t> RmdMotor::read_version() {
    auto reply = raw_command(RmdCommand::version);
    if (!reply) return reply.error();
    return detail::load_le<std::uint32_t>(&reply.value().data[4]);
}
Result<void> RmdMotor::set_comm_timeout_persistent(std::uint32_t timeout_ms) {
    std::array<std::uint8_t, 7> payload{};
    detail::store_le<std::uint32_t>(&payload[3], timeout_ms);
    auto reply = raw_command(RmdCommand::comm_timeout, payload);
    if (!reply) return reply.error();
    return {};
}
Result<void> RmdMotor::set_baudrate_persistent(RmdBaudrate value) {
    CanFrame frame{kSendBase + id_, 8, {}};
    frame.data[0] = static_cast<std::uint8_t>(RmdCommand::baudrate);
    frame.data[7] = static_cast<std::uint8_t>(value);
    return bus_.send(frame);
}

Result<std::string> RmdMotor::read_model() {
    // 型号字符串被拆成三段，每段回复 DATA[3:7] 五个 ASCII 字节。逐段请求可以兼容
    // RMD-X8-P20-120 等超过单帧容量的型号名称。
    std::string model;
    for (std::uint8_t index = 1; index <= 3; ++index) {
        std::array<std::uint8_t, 7> payload{};
        payload[0] = 1;
        payload[1] = index;
        auto reply = raw_command(RmdCommand::model, payload);
        if (!reply) return reply.error();
        for (std::size_t i = 3; i < 8; ++i) {
            const char value = static_cast<char>(reply.value().data[i]);
            if (value != '\0' && value != ' ') model.push_back(value);
        }
    }
    return model;
}

Result<void> RmdMotor::set_active_reply(RmdCommand command, bool enabled,
                                        std::uint16_t interval_10ms) {
    CanFrame frame{kSendBase + id_, 8, {}};
    frame.data[0] = static_cast<std::uint8_t>(RmdCommand::active_reply);
    frame.data[1] = static_cast<std::uint8_t>(command);
    frame.data[2] = enabled ? 1U : 0U;
    detail::store_le<std::uint16_t>(&frame.data[3], interval_10ms);
    // 0xB6 自身不回复。把它错误地走同步事务会稳定等待到超时，掩盖实际配置已生效。
    return bus_.send(frame);
}

Result<CanFrame> RmdMotor::function_control(RmdFunction function, std::int32_t value) {
    std::array<std::uint8_t, 7> payload{};
    payload[0] = static_cast<std::uint8_t>(function);
    detail::store_le<std::int32_t>(&payload[3], value);
    return raw_command(RmdCommand::function_control, payload);
}

Result<void> RmdMotor::clear_multi_turn() {
    auto value = function_control(RmdFunction::clear_multi_turn); return value ? Result<void>{} : Result<void>{value.error()};
}
Result<void> RmdMotor::set_can_filter(bool enabled) {
    auto value = function_control(RmdFunction::can_id_filter, enabled ? 1 : 0); return value ? Result<void>{} : Result<void>{value.error()};
}
Result<void> RmdMotor::set_error_auto_send(bool enabled) {
    auto value = function_control(RmdFunction::error_send, enabled ? 1 : 0); return value ? Result<void>{} : Result<void>{value.error()};
}
Result<void> RmdMotor::set_multi_turn_save(bool enabled) {
    auto value = function_control(RmdFunction::multi_turn_save, enabled ? 1 : 0); return value ? Result<void>{} : Result<void>{value.error()};
}
Result<void> RmdMotor::set_can_id_persistent(std::uint8_t new_id) {
    if (!valid_id(new_id) || new_id == id_) return Error{ErrorCode::out_of_range};
    CanFrame request{kSendBase + id_, 8, {}};
    request.data[0] = static_cast<std::uint8_t>(RmdCommand::function_control);
    request.data[1] = static_cast<std::uint8_t>(RmdFunction::set_can_id);
    detail::store_le<std::int32_t>(&request.data[4], new_id);
    // 厂家不同固件存在“用旧 ID 回应”和“立即用新 ID 回应”两种行为，同时注册两个 matcher。
    auto value = bus_.transact_any(
        request,
        {kReplyBase + id_, static_cast<int>(RmdCommand::function_control), 8},
        {kReplyBase + new_id, static_cast<int>(RmdCommand::function_control), 8},
        std::max(timeout_, std::chrono::milliseconds(250)));
    if (!value) return value.error();
    id_ = new_id;
    return {};
}
Result<void> RmdMotor::set_position_limit_persistent(double angle_rad, bool positive) {
    if (!detail::finite(angle_rad)) return Error{ErrorCode::invalid_argument};
    const auto raw = std::llround(rad_to_deg(angle_rad) * 100.0);
    if (raw < INT32_MIN || raw > INT32_MAX) return Error{ErrorCode::out_of_range};
    auto value = function_control(positive ? RmdFunction::positive_position_limit :
                                  RmdFunction::negative_position_limit, static_cast<std::int32_t>(raw));
    return value ? Result<void>{} : Result<void>{value.error()};
}
Result<void> RmdMotor::set_error_auto_recover(bool enabled) {
    auto value = function_control(RmdFunction::error_auto_recover, enabled ? 1 : 0); return value ? Result<void>{} : Result<void>{value.error()};
}

Result<void> RmdMotor::broadcast(CanBus& bus, RmdCommand command,
                                 const std::array<std::uint8_t, 7>& payload) {
    CanFrame frame{kBroadcastId, 8, {}};
    frame.data[0] = static_cast<std::uint8_t>(command);
    std::copy(payload.begin(), payload.end(), frame.data.begin() + 1);
    return bus.send(frame);
}

Result<std::array<std::uint8_t, 8>> RmdMotor::encode_mit(const MitCommand& command,
                                                         double peak_torque_nm) noexcept {
    if (!detail::finite(peak_torque_nm) || peak_torque_nm <= 0.0) return Error{ErrorCode::invalid_argument};
    // 量化范围来自 V4.4：P 16bit，V/Kp/Kd/T 各 12bit。12bit 字段跨字节交错，
    // 不能通过直接 memcpy 结构体实现，否则会受编译器位域布局和端序影响。
    auto p = detail::float_to_uint(command.position_rad, -12.566, 12.566, 16);
    auto v = detail::float_to_uint(command.velocity_rad_s, -45.0, 45.0, 12);
    auto kp = detail::float_to_uint(command.kp, 0.0, 500.0, 12);
    auto kd = detail::float_to_uint(command.kd, 0.0, 50.0, 12);
    auto t = detail::float_to_uint(command.torque_ff_nm, -peak_torque_nm, peak_torque_nm, 12);
    if (!p) return p.error();
    if (!v) return v.error();
    if (!kp) return kp.error();
    if (!kd) return kd.error();
    if (!t) return t.error();
    std::array<std::uint8_t, 8> data{};
    data[0] = static_cast<std::uint8_t>(p.value() >> 8U);
    data[1] = static_cast<std::uint8_t>(p.value());
    data[2] = static_cast<std::uint8_t>(v.value() >> 4U);
    data[3] = static_cast<std::uint8_t>(((v.value() & 0xFU) << 4U) | (kp.value() >> 8U));
    data[4] = static_cast<std::uint8_t>(kp.value());
    data[5] = static_cast<std::uint8_t>(kd.value() >> 4U);
    data[6] = static_cast<std::uint8_t>(((kd.value() & 0xFU) << 4U) | (t.value() >> 8U));
    data[7] = static_cast<std::uint8_t>(t.value());
    return data;
}

Result<MotorState> RmdMotor::decode_mit(const CanFrame& frame, double peak_torque_nm) noexcept {
    if (frame.dlc != 8U || !detail::finite(peak_torque_nm) || peak_torque_nm <= 0.0) {
        return Error{ErrorCode::protocol_error};
    }
    // RMD 回复 DATA[0] 是电机 ID，不是命令字；有效反馈从 DATA[1] 开始。
    const std::uint32_t p = (frame.data[1] << 8U) | frame.data[2];
    const std::uint32_t v = (frame.data[3] << 4U) | (frame.data[4] >> 4U);
    const std::uint32_t t = ((frame.data[4] & 0xFU) << 8U) | frame.data[5];
    MotorState state{};
    state.position_rad = detail::uint_to_float(p, -12.566, 12.566, 16);
    state.velocity_rad_s = detail::uint_to_float(v, -45.0, 45.0, 12);
    state.torque_nm = detail::uint_to_float(t, -peak_torque_nm, peak_torque_nm, 12);
    state.valid_fields = state_position | state_velocity | state_torque;
    state.timestamp = std::chrono::steady_clock::now();
    return state;
}

Result<void> RmdMotor::send_mit(const MitCommand& command, bool realtime) noexcept {
    auto encoded = encode_mit(command, peak_torque_nm_);
    if (!encoded) return encoded.error();
    CanFrame frame{kMitSendBase + id_, 8, encoded.value()};
    return realtime ? bus_.send_realtime(frame) : bus_.send(frame);
}

Result<void> RmdMotor::send_mit_realtime(const MitCommand& command) noexcept {
    return send_mit(command, true);
}

Result<MotorState> RmdMotor::command_mit(const MitCommand& command) {
    auto encoded = encode_mit(command, peak_torque_nm_);
    if (!encoded) return encoded.error();
    CanFrame request{kMitSendBase + id_, 8, encoded.value()};
    auto reply = bus_.transact(request, {kMitReplyBase + id_, -1, 8}, timeout_);
    if (!reply) return reply.error();
    auto state = decode_mit(reply.value(), peak_torque_nm_);
    if (state) store_state(state.value());
    return state;
}

Result<MotorState> RmdMotor::command_torque(double torque_nm) {
    // RMD 常规 A1 接口的物理量是电流，无法在不知道力矩常数时提供 N·m 语义。
    // 统一接口因此采用 Kp=Kd=0 的 MIT 前馈力矩；族专用 torque_control_a() 仍提供 A1。
    return command_mit({0.0, 0.0, 0.0, 0.0, torque_nm});
}
Result<MotorState> RmdMotor::command_velocity(double velocity_rad_s) {
    auto status = speed_control(velocity_rad_s);
    if (!status) return status.error();
    return state_from_status2(status.value());
}
Result<MotorState> RmdMotor::command_position(const PositionCommand& command) {
    auto status = position_control(command);
    if (!status) return status.error();
    return state_from_status2(status.value());
}
Result<MotorState> RmdMotor::read_state() {
    auto angle = read_multi_turn_angle_rad();
    if (!angle) return angle.error();
    auto status = read_status2();
    if (!status) return status.error();
    auto state = state_from_status2(status.value());
    if (!state) return state.error();
    state.value().position_rad = angle.value();
    state.value().valid_fields |= state_position;
    store_state(state.value());
    return state.value();
}

Result<MotorState> RmdMotor::state_from_status2(const RmdStatus2& status) {
    MotorState state{};
    state.velocity_rad_s = status.speed_rad_s;
    state.current_a = status.torque_current_a;
    state.temperature_c = status.temperature_c;
    state.valid_fields = state_velocity | state_current | state_temperature;
    state.timestamp = std::chrono::steady_clock::now();
    store_state(state);
    return state;
}

void RmdMotor::store_state(const MotorState& update) {
    // 各回复只更新自己携带的字段，绝不能用默认 0 覆盖其他命令刚更新的值。
    // valid_fields 是合并依据，sequence 则让调用者判断快照是否比上次更新。
    std::lock_guard<std::mutex> lock(state_mutex_);
    if ((update.valid_fields & state_position) != 0U) state_.position_rad = update.position_rad;
    if ((update.valid_fields & state_velocity) != 0U) state_.velocity_rad_s = update.velocity_rad_s;
    if ((update.valid_fields & state_torque) != 0U) state_.torque_nm = update.torque_nm;
    if ((update.valid_fields & state_current) != 0U) state_.current_a = update.current_a;
    if ((update.valid_fields & state_temperature) != 0U) state_.temperature_c = update.temperature_c;
    if ((update.valid_fields & state_voltage) != 0U) state_.bus_voltage_v = update.bus_voltage_v;
    if ((update.valid_fields & state_fault) != 0U) state_.faults = update.faults;
    state_.valid_fields |= update.valid_fields;
    state_.timestamp = update.timestamp;
    ++state_.sequence;
}

Result<MotorState> RmdMotor::latest_state() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (state_.sequence == 0U) return Error{ErrorCode::not_initialized};
    return state_;
}

void RmdMotor::on_frame(const CanFrame& frame) {
    // 主动回复与同步回复都会到达这里。这里只解析能安全识别且可用于统一状态缓存的帧；
    // 其他完整原始帧仍由同步事务直接返回给对应族专用方法。
    if (frame.id == kMitReplyBase + id_ && frame.dlc == 8U) {
        auto decoded = decode_mit(frame, peak_torque_nm_);
        if (decoded) store_state(decoded.value());
        return;
    }
    if (frame.id != kReplyBase + id_ || frame.dlc != 8U) return;
    if (frame.data[0] == static_cast<std::uint8_t>(RmdCommand::read_status2) ||
        frame.data[0] == static_cast<std::uint8_t>(RmdCommand::torque_control) ||
        frame.data[0] == static_cast<std::uint8_t>(RmdCommand::speed_control) ||
        frame.data[0] == static_cast<std::uint8_t>(RmdCommand::absolute_position) ||
        frame.data[0] == static_cast<std::uint8_t>(RmdCommand::incremental_position)) {
        auto decoded = decode_status2_frame(frame, frame.data[0]);
        if (decoded) state_from_status2(decoded.value());
    }
}

} // namespace arm_motor
