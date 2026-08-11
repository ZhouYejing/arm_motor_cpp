#include "arm_motor/arm_motor.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>

using namespace arm_motor;

int main() {
    // 两种 MIT 协议的零命令黄金帧。
    const std::array<std::uint8_t, 8> zero{{0x80, 0x00, 0x80, 0x00, 0x00, 0x00, 0x08, 0x00}};
    auto rmd = RmdMotor::encode_mit({}, 10.0);
    assert(rmd && rmd.value() == zero);
    auto ze = Ze300Motor::encode_mit({}, {95.5, 45.0, 18.0});
    assert(ze && ze.value() == zero);

    auto invalid_rmd = RmdMotor::encode_mit({13.0, 0, 0, 0, 0}, 10.0);
    assert(!invalid_rmd && invalid_rmd.error().code == ErrorCode::out_of_range);
    auto invalid_ze = Ze300Motor::encode_mit(
        {std::numeric_limits<double>::quiet_NaN(), 0, 0, 0, 0}, {1, 1, 1});
    assert(!invalid_ze);

    CanFrame ze_reply{1, 7, {0xF1, 0x80, 0x00, 0x80, 0x08, 0x00, 0x01, 0x00}};
    auto ze_state = Ze300Motor::decode_mit(ze_reply, {95.5, 45.0, 18.0});
    assert(ze_state);
    assert(std::abs(ze_state.value().position_rad) < 0.01);
    assert(std::abs(ze_state.value().velocity_rad_s) < 0.02);

    CanFrame rmd_reply{0x501, 8, {1, 0x80, 0x00, 0x80, 0x08, 0x00, 0, 0}};
    auto rmd_state = RmdMotor::decode_mit(rmd_reply, 10.0);
    assert(rmd_state && std::abs(rmd_state.value().torque_nm) < 0.01);

    ReplyMatcher matcher{0x241, 0x9C, 8};
    assert(matcher.matches({0x241, 8, {0x9C}}));
    assert(!matcher.matches({0x242, 8, {0x9C}}));
    assert(std::abs(deg_to_rad(180.0) - kPi) < 1e-12);
    assert(std::abs(rpm_to_rad_s(60.0) - 2.0 * kPi) < 1e-12);

    // 命令枚举端点用于防止协议表在重构时被误删。
    static_assert(static_cast<std::uint8_t>(RmdCommand::function_control) == 0x20);
    static_assert(static_cast<std::uint8_t>(RmdCommand::active_reply) == 0xB6);
    static_assert(static_cast<std::uint8_t>(Ze300Command::restart) == 0x00);
    static_assert(static_cast<std::uint8_t>(Ze300Command::mit_state) == 0xF1);
    std::cout << "protocol tests passed\n";
    return 0;
}
