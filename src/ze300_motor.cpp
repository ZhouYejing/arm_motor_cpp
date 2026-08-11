#include "arm_motor/ze300_motor.hpp"

#include "protocol_utils.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace arm_motor {
namespace {
constexpr double kCountsPerRevolution = 16384.0;
constexpr std::uint32_t kRequestFlag = 0x100;
constexpr std::uint32_t kMitFlag = 0x500;

// ZE300 与 RMD 的寻址方式不同：普通主机请求置 Bit[8]，电机回复只使用设备地址；
// MIT 主机帧再置 Bit[10]，反馈仍回到普通设备地址并以 0xF1 开头。

bool valid_address(std::uint8_t address) noexcept { return address != 0U && address != 0xFFU; }
double counts_to_rad(std::int32_t value) noexcept { return value * (2.0 * kPi / kCountsPerRevolution); }

Result<std::int32_t> scaled_i32(double value, double scale) {
    // ZE300 多个控制量使用“有符号 int32 × 比例因子”。统一辅助函数同时完成
    // 非有限值拒绝、四舍五入和编码范围校验。
    if (!detail::finite(value)) return Error{ErrorCode::invalid_argument};
    const auto raw = std::llround(value / scale);
    if (raw < std::numeric_limits<std::int32_t>::min() || raw > std::numeric_limits<std::int32_t>::max()) {
        return Error{ErrorCode::out_of_range};
    }
    return static_cast<std::int32_t>(raw);
}

Result<ZePosition> decode_position(const CanFrame& frame, std::uint8_t command) {
    if (frame.dlc != 7U || frame.data[0] != command) return Error{ErrorCode::protocol_error, 0, frame.id, command};
    return ZePosition{detail::load_le<std::uint16_t>(&frame.data[1]),
                      detail::load_le<std::int32_t>(&frame.data[3])};
}
}

double ZePosition::single_turn_rad() const noexcept { return counts_to_rad(single_turn_count); }
double ZePosition::total_rad() const noexcept { return counts_to_rad(total_count); }

Ze300Motor::Ze300Motor(CanBus& bus, std::uint8_t address, std::chrono::milliseconds timeout)
    : bus_(bus), address_(address), timeout_(timeout) {
    subscription_ = bus_.subscribe([this](const CanFrame& frame) { on_frame(frame); });
}
Ze300Motor::~Ze300Motor() { bus_.unsubscribe(subscription_); }

Capabilities Ze300Motor::capabilities() const noexcept {
    return capability(Capability::torque) | capability(Capability::velocity) |
           capability(Capability::position) | capability(Capability::mit) |
           capability(Capability::brake) | capability(Capability::active_report);
}

Result<CanFrame> Ze300Motor::raw_request(Ze300Command command, const std::uint8_t* payload,
                                         std::size_t size, int expected_dlc) {
    if (!valid_address(address_) || size > 7U) return Error{ErrorCode::invalid_argument};
    // ZE300 普通命令 DLC 是可变的，读取通常只有命令字 1 byte，写入则追加参数。
    // 这与 RMD 固定 8 byte 的规则不同，不能共用补零逻辑。
    CanFrame frame{};
    frame.id = kRequestFlag | address_;
    frame.dlc = static_cast<std::uint8_t>(size + 1U);
    frame.data[0] = static_cast<std::uint8_t>(command);
    if (payload != nullptr) std::copy(payload, payload + size, frame.data.begin() + 1);
    return bus_.transact(frame, {address_, frame.data[0], expected_dlc}, timeout_);
}

Result<void> Ze300Motor::restart() {
    // 0x00 重启命令使用手册规定的 8 字节交替测试图案，设备立即重启且不应答。
    CanFrame frame{kRequestFlag | address_, 8, {}};
    frame.data = {0x00, 0xFF, 0x00, 0xFF, 0x00, 0xFF, 0x00, 0xFF};
    return bus_.send(frame);
}

Result<ZeVersion> Ze300Motor::read_version() {
    auto reply = raw_request(Ze300Command::version, nullptr, 0, 8);
    if (!reply) return reply.error();
    return ZeVersion{detail::load_le<std::uint16_t>(&reply.value().data[1]),
                     detail::load_le<std::uint16_t>(&reply.value().data[3]),
                     detail::load_le<std::uint16_t>(&reply.value().data[5]), reply.value().data[7]};
}

Result<double> Ze300Motor::read_q_current_a() {
    auto reply = raw_request(Ze300Command::q_current, nullptr, 0, 5);
    if (!reply) return reply.error();
    return detail::load_le<std::int32_t>(&reply.value().data[1]) * 0.001;
}
Result<double> Ze300Motor::read_velocity_rad_s() {
    auto reply = raw_request(Ze300Command::velocity, nullptr, 0, 5);
    if (!reply) return reply.error();
    return rpm_to_rad_s(detail::load_le<std::int32_t>(&reply.value().data[1]) * 0.01);
}
Result<ZePosition> Ze300Motor::read_position() {
    auto reply = raw_request(Ze300Command::position, nullptr, 0, 7);
    if (!reply) return reply.error();
    auto value = decode_position(reply.value(), static_cast<std::uint8_t>(Ze300Command::position));
    if (value) {
        MotorState state{}; state.position_rad = value.value().total_rad();
        state.valid_fields = state_position; state.timestamp = std::chrono::steady_clock::now(); store_state(state);
    }
    return value;
}
Result<ZeTelemetry> Ze300Motor::read_telemetry() {
    auto reply = raw_request(Ze300Command::telemetry, nullptr, 0, 8);
    if (!reply) return reply.error();
    const auto& data = reply.value().data;
    ZeTelemetry value{data[1], detail::load_le<std::int16_t>(&data[2]) * 0.001,
                      rpm_to_rad_s(detail::load_le<std::int16_t>(&data[4]) * 0.01),
                      counts_to_rad(detail::load_le<std::uint16_t>(&data[6]))};
    MotorState state{}; state.position_rad = value.single_turn_rad; state.velocity_rad_s = value.velocity_rad_s;
    state.current_a = value.q_current_a; state.temperature_c = value.temperature_c;
    state.valid_fields = state_position | state_velocity | state_current | state_temperature;
    state.timestamp = std::chrono::steady_clock::now(); store_state(state);
    return value;
}
Result<ZeStatus> Ze300Motor::read_status() {
    auto reply = raw_request(Ze300Command::status, nullptr, 0, 8);
    if (!reply) return reply.error();
    const auto& data = reply.value().data;
    ZeStatus value{detail::load_le<std::uint16_t>(&data[1]) * 0.01,
                   detail::load_le<std::uint16_t>(&data[3]) * 0.01, data[5],
                   static_cast<ZeRunMode>(data[6]), data[7]};
    state_from_status(value);
    return value;
}
Result<std::uint8_t> Ze300Motor::clear_faults() {
    auto reply = raw_request(Ze300Command::clear_fault, nullptr, 0, 2);
    if (!reply) return reply.error();
    return reply.value().data[1];
}
Result<ZeMotorParameters> Ze300Motor::read_motor_parameters() {
    auto reply = raw_request(Ze300Command::motor_parameters, nullptr, 0, 7);
    if (!reply) return reply.error();
    // 3.09b0 将 DATA[1] 和 DATA[6] 标为空，但量产旧固件可能在 DATA[1] 保留极对数。
    // 驱动不猜测旧字段语义，只原样保存供诊断。
    ZeMotorParameters value{detail::load_le<float>(&reply.value().data[2]),
                            reply.value().data[1], reply.value().data[6]};
    if (!detail::finite(value.torque_constant_nm_per_a) || value.torque_constant_nm_per_a <= 0.0) {
        return Error{ErrorCode::protocol_error};
    }
    torque_constant_nm_per_a_ = value.torque_constant_nm_per_a;
    return value;
}
Result<std::uint16_t> Ze300Motor::set_current_position_zero_persistent() {
    auto reply = raw_request(Ze300Command::set_zero, nullptr, 0, 3);
    if (!reply) return reply.error();
    return detail::load_le<std::uint16_t>(&reply.value().data[1]);
}

struct ParameterSpec { bool floating; bool sixteen; double scale; };
static ParameterSpec parameter_spec(Ze300Parameter parameter) {
    // 同一组“读 DLC=1、写 DLC=1+参数”的命令有三种线格式：float32、uint16、uint32。
    // 比例因子在此形成唯一数据源，避免读写路径使用不同单位。
    switch (parameter) {
    case Ze300Parameter::position_kp: case Ze300Parameter::position_ki:
    case Ze300Parameter::velocity_kp: case Ze300Parameter::velocity_ki:
    case Ze300Parameter::filter_inertia: return {true, false, 1.0};
    case Ze300Parameter::filter_bandwidth: return {false, true, 1.0};
    case Ze300Parameter::position_max_velocity: case Ze300Parameter::velocity_acceleration:
    case Ze300Parameter::trapezoid_acceleration: case Ze300Parameter::trapezoid_deceleration:
        return {false, false, 0.01};
    default: return {false, false, 0.001};
    }
}

Result<double> Ze300Motor::read_parameter(Ze300Parameter parameter) {
    const auto spec = parameter_spec(parameter);
    auto reply = raw_request(static_cast<Ze300Command>(parameter), nullptr, 0, spec.sixteen ? 3 : 5);
    if (!reply) return reply.error();
    if (spec.floating) {
        const float value = detail::load_le<float>(&reply.value().data[1]);
        if (!std::isfinite(value)) return Error{ErrorCode::protocol_error};
        return value;
    }
    if (spec.sixteen) return detail::load_le<std::uint16_t>(&reply.value().data[1]) * spec.scale;
    return detail::load_le<std::uint32_t>(&reply.value().data[1]) * spec.scale;
}

Result<double> Ze300Motor::write_parameter(Ze300Parameter parameter, double value) {
    if (!detail::finite(value) || value < 0.0) return Error{ErrorCode::invalid_argument};
    const auto spec = parameter_spec(parameter);
    std::array<std::uint8_t, 4> payload{};
    std::size_t length = 4;
    if (spec.floating) detail::store_le<float>(payload.data(), static_cast<float>(value));
    else {
        const auto raw = std::llround(value / spec.scale);
        const auto maximum = spec.sixteen ? 0xFFFFLL : 0xFFFFFFFFLL;
        if (raw < 0 || raw > maximum) return Error{ErrorCode::out_of_range};
        if (spec.sixteen) { detail::store_le<std::uint16_t>(payload.data(), static_cast<std::uint16_t>(raw)); length = 2; }
        else detail::store_le<std::uint32_t>(payload.data(), static_cast<std::uint32_t>(raw));
    }
    auto reply = raw_request(static_cast<Ze300Command>(parameter), payload.data(), length,
                             spec.sixteen ? 3 : 5);
    if (!reply) return reply.error();
    if (spec.floating) return static_cast<double>(detail::load_le<float>(&reply.value().data[1]));
    if (spec.sixteen) return detail::load_le<std::uint16_t>(&reply.value().data[1]) * spec.scale;
    return detail::load_le<std::uint32_t>(&reply.value().data[1]) * spec.scale;
}

Result<std::uint8_t> Ze300Motor::read_device_address() {
    auto reply = raw_request(Ze300Command::device_address, nullptr, 0, 2);
    if (!reply) return reply.error();
    return reply.value().data[1];
}
Result<void> Ze300Motor::set_device_address_persistent(std::uint8_t address) {
    // 地址写入后需要重启/重新上电才保证生效。只有确认回复内容后才更新本地 address_。
    if (!valid_address(address) || address == address_) return Error{ErrorCode::out_of_range};
    auto reply = raw_request(Ze300Command::device_address, &address, 1, 2);
    if (!reply) return reply.error();
    if (reply.value().data[1] != address) return Error{ErrorCode::protocol_error};
    address_ = address; return {};
}

Result<double> Ze300Motor::control_current_a(double current_a) {
    auto raw = scaled_i32(current_a, 0.001); if (!raw) return raw.error();
    std::array<std::uint8_t, 4> payload{}; detail::store_le<std::int32_t>(payload.data(), raw.value());
    auto reply = raw_request(Ze300Command::control_current, payload.data(), 4, 5);
    if (!reply) return reply.error();
    return detail::load_le<std::int32_t>(&reply.value().data[1]) * 0.001;
}
Result<double> Ze300Motor::control_velocity(double velocity_rad_s) {
    auto raw = scaled_i32(rad_s_to_rpm(velocity_rad_s), 0.01); if (!raw) return raw.error();
    std::array<std::uint8_t, 4> payload{}; detail::store_le<std::int32_t>(payload.data(), raw.value());
    auto reply = raw_request(Ze300Command::control_velocity, payload.data(), 4, 5);
    if (!reply) return reply.error();
    return rpm_to_rad_s(detail::load_le<std::int32_t>(&reply.value().data[1]) * 0.01);
}
Result<ZePosition> Ze300Motor::control_position(double position_rad, PositionReference reference) {
    if (reference == PositionReference::single_turn) return Error{ErrorCode::unsupported};
    auto raw = scaled_i32(position_rad, 2.0 * kPi / kCountsPerRevolution); if (!raw) return raw.error();
    std::array<std::uint8_t, 4> payload{}; detail::store_le<std::int32_t>(payload.data(), raw.value());
    const auto command = reference == PositionReference::relative ? Ze300Command::control_relative_position :
                                                                    Ze300Command::control_absolute_position;
    auto reply = raw_request(command, payload.data(), 4, 7);
    if (!reply) return reply.error();
    return decode_position(reply.value(), static_cast<std::uint8_t>(command));
}
Result<ZePosition> Ze300Motor::return_home() {
    auto reply = raw_request(Ze300Command::return_home, nullptr, 0, 7);
    if (!reply) return reply.error();
    return decode_position(reply.value(), static_cast<std::uint8_t>(Ze300Command::return_home));
}

Result<ZeCommTimeout> Ze300Motor::read_comm_timeout() {
    auto reply = raw_request(Ze300Command::comm_timeout, nullptr, 0, 5);
    if (!reply) return reply.error();
    return ZeCommTimeout{reply.value().data[1] != 0U,
                         detail::load_le<std::uint16_t>(&reply.value().data[2]), reply.value().data[4]};
}
Result<ZeCommTimeout> Ze300Motor::set_comm_timeout(ZeCommTimeout config) {
    std::array<std::uint8_t, 4> payload{}; payload[0] = config.enabled ? 1U : 0U;
    detail::store_le<std::uint16_t>(&payload[1], config.timeout_ms); payload[3] = config.actions;
    auto reply = raw_request(Ze300Command::comm_timeout, payload.data(), 4, 5);
    if (!reply) return reply.error();
    return ZeCommTimeout{reply.value().data[1] != 0U,
                         detail::load_le<std::uint16_t>(&reply.value().data[2]), reply.value().data[4]};
}
Result<ZeBrakeState> Ze300Motor::read_brake_state() { return set_brake_state(ZeBrakeState::read); }
Result<ZeBrakeState> Ze300Motor::set_brake_state(ZeBrakeState state) {
    const auto raw = static_cast<std::uint8_t>(state);
    auto reply = raw_request(Ze300Command::brake, &raw, 1, 2);
    if (!reply) return reply.error();
    return static_cast<ZeBrakeState>(reply.value().data[1]);
}
Result<void> Ze300Motor::disable(bool wait_reply) {
    if (wait_reply) {
        auto reply = raw_request(Ze300Command::disable, nullptr, 0, 8);
        if (!reply) return reply.error();
        return {};
    }
    CanFrame frame{kRequestFlag | address_, 1, {}}; frame.data[0] = static_cast<std::uint8_t>(Ze300Command::disable);
    return bus_.send(frame);
}

static Result<ZePosition> profiled(Ze300Motor& motor, Ze300Command command, double position_rad,
                                  PositionReference reference) {
    if (reference == PositionReference::single_turn) return Error{ErrorCode::unsupported};
    auto raw = scaled_i32(position_rad, 2.0 * kPi / kCountsPerRevolution); if (!raw) return raw.error();
    // DA/DC 比普通 C2/C3 多一个位置类型字节：0=绝对，1=相对。
    std::array<std::uint8_t, 5> payload{}; payload[0] = reference == PositionReference::relative ? 1U : 0U;
    detail::store_le<std::int32_t>(&payload[1], raw.value());
    auto reply = motor.raw_request(command, payload.data(), 5, 7);
    if (!reply) return reply.error();
    return decode_position(reply.value(), static_cast<std::uint8_t>(command));
}
Result<ZePosition> Ze300Motor::control_trapezoid(double position_rad, PositionReference reference) {
    return profiled(*this, Ze300Command::control_trapezoid, position_rad, reference);
}
Result<ZePosition> Ze300Motor::control_filtered_position(double position_rad, PositionReference reference) {
    return profiled(*this, Ze300Command::control_filtered_position, position_rad, reference);
}

Result<ZeMitLimits> Ze300Motor::read_mit_limits() {
    // F0 三个 uint16 比例分别为 0.1 rad、0.01 rad/s、0.01 N·m。
    // 编解码前必须缓存真实设备值，不能把软件安全限值代替编码满量程。
    auto reply = raw_request(Ze300Command::mit_limits, nullptr, 0, 7);
    if (!reply) return reply.error();
    mit_limits_ = {detail::load_le<std::uint16_t>(&reply.value().data[1]) * 0.1,
                   detail::load_le<std::uint16_t>(&reply.value().data[3]) * 0.01,
                   detail::load_le<std::uint16_t>(&reply.value().data[5]) * 0.01};
    if (mit_limits_.position_rad <= 0.0 || mit_limits_.velocity_rad_s <= 0.0 || mit_limits_.torque_nm <= 0.0) {
        return Error{ErrorCode::protocol_error};
    }
    return mit_limits_;
}
Result<ZeMitLimits> Ze300Motor::set_mit_limits_persistent(ZeMitLimits limits) {
    // F0 是少数掉电保存的 ZE300 配置。这里只负责协议写入，不自动调用，避免启动时磨损 Flash。
    if (!detail::finite(limits.position_rad) || !detail::finite(limits.velocity_rad_s) ||
        !detail::finite(limits.torque_nm) || limits.position_rad <= 0.0 ||
        limits.velocity_rad_s <= 0.0 || limits.torque_nm <= 0.0) return Error{ErrorCode::invalid_argument};
    const auto p = std::llround(limits.position_rad * 10.0), v = std::llround(limits.velocity_rad_s * 100.0),
               t = std::llround(limits.torque_nm * 100.0);
    if (p > 0xFFFF || v > 0xFFFF || t > 0xFFFF) return Error{ErrorCode::out_of_range};
    std::array<std::uint8_t, 6> payload{};
    detail::store_le<std::uint16_t>(&payload[0], static_cast<std::uint16_t>(p));
    detail::store_le<std::uint16_t>(&payload[2], static_cast<std::uint16_t>(v));
    detail::store_le<std::uint16_t>(&payload[4], static_cast<std::uint16_t>(t));
    auto reply = raw_request(Ze300Command::mit_limits, payload.data(), 6, 7);
    if (!reply) return reply.error();
    return read_mit_limits();
}

Result<std::array<std::uint8_t, 8>> Ze300Motor::encode_mit(const MitCommand& command,
                                                           ZeMitLimits limits) noexcept {
    if (limits.position_rad <= 0.0 || limits.velocity_rad_s <= 0.0 || limits.torque_nm <= 0.0) {
        return Error{ErrorCode::not_initialized};
    }
    // 布局与 RMD 的 8 字节 MIT 命令相同，但 P/V/T 对称范围来自设备 F0，且 Kd 上限为 5。
    auto p = detail::float_to_uint(command.position_rad, -limits.position_rad, limits.position_rad, 16);
    auto v = detail::float_to_uint(command.velocity_rad_s, -limits.velocity_rad_s, limits.velocity_rad_s, 12);
    auto kp = detail::float_to_uint(command.kp, 0.0, 500.0, 12);
    auto kd = detail::float_to_uint(command.kd, 0.0, 5.0, 12);
    auto t = detail::float_to_uint(command.torque_ff_nm, -limits.torque_nm, limits.torque_nm, 12);
    if (!p) return p.error();
    if (!v) return v.error();
    if (!kp) return kp.error();
    if (!kd) return kd.error();
    if (!t) return t.error();
    std::array<std::uint8_t, 8> data{};
    data[0] = static_cast<std::uint8_t>(p.value() >> 8U); data[1] = static_cast<std::uint8_t>(p.value());
    data[2] = static_cast<std::uint8_t>(v.value() >> 4U);
    data[3] = static_cast<std::uint8_t>(((v.value() & 0xFU) << 4U) | (kp.value() >> 8U));
    data[4] = static_cast<std::uint8_t>(kp.value()); data[5] = static_cast<std::uint8_t>(kd.value() >> 4U);
    data[6] = static_cast<std::uint8_t>(((kd.value() & 0xFU) << 4U) | (t.value() >> 8U));
    data[7] = static_cast<std::uint8_t>(t.value()); return data;
}
Result<MotorState> Ze300Motor::decode_mit(const CanFrame& frame, ZeMitLimits limits) noexcept {
    if (frame.dlc != 7U || frame.data[0] != static_cast<std::uint8_t>(Ze300Command::mit_state)) {
        return Error{ErrorCode::protocol_error};
    }
    // F1 首字节是命令码；最后一个字节为 MIT 模式和故障状态位，中间为紧凑反馈位域。
    const std::uint32_t p = (frame.data[1] << 8U) | frame.data[2];
    const std::uint32_t v = (frame.data[3] << 4U) | (frame.data[4] >> 4U);
    const std::uint32_t t = ((frame.data[4] & 0xFU) << 8U) | frame.data[5];
    MotorState state{}; state.position_rad = detail::uint_to_float(p, -limits.position_rad, limits.position_rad, 16);
    state.velocity_rad_s = detail::uint_to_float(v, -limits.velocity_rad_s, limits.velocity_rad_s, 12);
    state.torque_nm = detail::uint_to_float(t, -limits.torque_nm, limits.torque_nm, 12);
    state.faults = (frame.data[6] & 0x02U) != 0U ? 1U : 0U;
    state.valid_fields = state_position | state_velocity | state_torque | state_fault;
    state.timestamp = std::chrono::steady_clock::now(); return state;
}
Result<void> Ze300Motor::send_mit(const MitCommand& command, bool realtime) noexcept {
    auto encoded = encode_mit(command, mit_limits_); if (!encoded) return encoded.error();
    CanFrame frame{kMitFlag | address_, 8, encoded.value()};
    return realtime ? bus_.send_realtime(frame) : bus_.send(frame);
}
Result<void> Ze300Motor::send_mit_realtime(const MitCommand& command) noexcept { return send_mit(command, true); }
Result<MotorState> Ze300Motor::command_mit(const MitCommand& command) {
    auto encoded = encode_mit(command, mit_limits_); if (!encoded) return encoded.error();
    CanFrame request{kMitFlag | address_, 8, encoded.value()};
    auto reply = bus_.transact(request, {address_, static_cast<int>(Ze300Command::mit_state), 7}, timeout_);
    if (!reply) return reply.error();
    auto state = decode_mit(reply.value(), mit_limits_);
    if (state) store_state(state.value());
    return state;
}
Result<MotorState> Ze300Motor::read_mit_state() {
    if (mit_limits_.position_rad <= 0.0) {
        auto limits = read_mit_limits();
        if (!limits) return limits.error();
    }
    auto reply = raw_request(Ze300Command::mit_state, nullptr, 0, 7);
    if (!reply) return reply.error();
    auto state = decode_mit(reply.value(), mit_limits_);
    if (state) store_state(state.value());
    return state;
}

Result<MotorState> Ze300Motor::command_torque(double torque_nm) {
    // ZE300 C0 原生单位是 A。统一 N·m 接口首次调用时读取 B0 力矩常数并缓存，
    // 后续只进行 torque/Kt 换算，不在 500Hz 路径重复查询。
    if (torque_constant_nm_per_a_ <= 0.0) {
        auto parameters = read_motor_parameters();
        if (!parameters) return parameters.error();
    }
    auto value = control_current_a(torque_nm / torque_constant_nm_per_a_); if (!value) return value.error();
    MotorState state{}; state.current_a = value.value(); state.torque_nm = value.value() * torque_constant_nm_per_a_;
    state.valid_fields = state_current | state_torque; state.timestamp = std::chrono::steady_clock::now(); store_state(state); return state;
}
Result<MotorState> Ze300Motor::command_velocity(double velocity_rad_s) {
    auto value = control_velocity(velocity_rad_s); if (!value) return value.error();
    MotorState state{}; state.velocity_rad_s = value.value(); state.valid_fields = state_velocity;
    state.timestamp = std::chrono::steady_clock::now(); store_state(state); return state;
}
Result<MotorState> Ze300Motor::command_position(const PositionCommand& command) {
    if (!detail::finite(command.max_velocity_rad_s) || command.max_velocity_rad_s <= 0.0) {
        return Error{ErrorCode::invalid_argument};
    }
    // ZE300 的位置限速是独立 RAM 参数；同步公共接口先更新 B2，再发送位置目标。
    // 该行为只影响易失 RAM，掉电后恢复，不会产生持久存储磨损。
    auto configured = write_parameter(Ze300Parameter::position_max_velocity,
                                      rad_s_to_rpm(command.max_velocity_rad_s));
    if (!configured) return configured.error();
    auto value = control_position(command.position_rad, command.reference); if (!value) return value.error();
    MotorState state{}; state.position_rad = value.value().total_rad(); state.valid_fields = state_position;
    state.timestamp = std::chrono::steady_clock::now(); store_state(state); return state;
}
Result<MotorState> Ze300Motor::read_state() {
    auto position = read_position(); if (!position) return position.error();
    auto telemetry = read_telemetry(); if (!telemetry) return telemetry.error();
    auto status = read_status(); if (!status) return status.error();
    return latest_state();
}
Result<MotorState> Ze300Motor::state_from_status(const ZeStatus& status) {
    MotorState state{}; state.bus_voltage_v = status.bus_voltage_v; state.current_a = status.bus_current_a;
    state.temperature_c = status.temperature_c; state.faults = status.faults;
    state.valid_fields = state_voltage | state_current | state_temperature | state_fault;
    state.timestamp = std::chrono::steady_clock::now(); store_state(state); return state;
}
void Ze300Motor::store_state(const MotorState& update) {
    // 状态、遥测、位置和 MIT 回复字段集合不同，因此按有效位做增量合并。
    std::lock_guard<std::mutex> lock(state_mutex_);
    if ((update.valid_fields & state_position) != 0U) state_.position_rad = update.position_rad;
    if ((update.valid_fields & state_velocity) != 0U) state_.velocity_rad_s = update.velocity_rad_s;
    if ((update.valid_fields & state_torque) != 0U) state_.torque_nm = update.torque_nm;
    if ((update.valid_fields & state_current) != 0U) state_.current_a = update.current_a;
    if ((update.valid_fields & state_temperature) != 0U) state_.temperature_c = update.temperature_c;
    if ((update.valid_fields & state_voltage) != 0U) state_.bus_voltage_v = update.bus_voltage_v;
    if ((update.valid_fields & state_fault) != 0U) state_.faults = update.faults;
    state_.valid_fields |= update.valid_fields; state_.timestamp = update.timestamp; ++state_.sequence;
}
Result<MotorState> Ze300Motor::latest_state() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (state_.sequence == 0U) return Error{ErrorCode::not_initialized};
    return state_;
}
void Ze300Motor::on_frame(const CanFrame& frame) {
    // ZE300 的 0xAE 可由固件每 200ms 主动上报；F1 也可能是 MIT 控制的异步反馈。
    // 两者无需存在同步 pending，也会持续刷新统一状态缓存。
    if (frame.id != address_ || frame.dlc == 0U) return;
    if (frame.data[0] == static_cast<std::uint8_t>(Ze300Command::mit_state) && mit_limits_.position_rad > 0.0) {
        auto state = decode_mit(frame, mit_limits_); if (state) store_state(state.value());
    } else if (frame.data[0] == static_cast<std::uint8_t>(Ze300Command::status) && frame.dlc == 8U) {
        ZeStatus status{detail::load_le<std::uint16_t>(&frame.data[1]) * 0.01,
                        detail::load_le<std::uint16_t>(&frame.data[3]) * 0.01, frame.data[5],
                        static_cast<ZeRunMode>(frame.data[6]), frame.data[7]}; state_from_status(status);
    }
}

} // namespace arm_motor
