#include "example_common.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <thread>

#ifndef EXAMPLE_KIND
#define EXAMPLE_KIND 1
#endif

namespace {

volatile std::sig_atomic_t stop_requested = 0;

extern "C" void handle_signal(int) { stop_requested = 1; }

struct HoldParameters {
    double kp{10.0};
    double kd{0.5};
    double torque_ff_nm{0.0};
};

template <typename Motor>
int hold_position(Motor& motor, double target_position_rad, const HoldParameters& parameters) {
    using Clock = std::chrono::steady_clock;
    using namespace std::chrono_literals;

    const arm_motor::MitCommand command{target_position_rad, 0.0, parameters.kp,
                                        parameters.kd, parameters.torque_ff_nm};
    constexpr auto period = 2ms;
    constexpr auto print_period = 100ms;
    constexpr std::uint64_t maximum_consecutive_failures = 3;

    auto next = Clock::now();
    auto next_print = next;
    std::uint64_t cycles = 0;
    std::uint64_t send_failures = 0;
    std::uint64_t consecutive_failures = 0;
    std::uint64_t deadline_misses = 0;
    std::cout << std::fixed << std::setprecision(4)
              << "保持目标=" << arm_motor::rad_to_deg(target_position_rad) << " deg, Kp="
              << parameters.kp << ", Kd=" << parameters.kd
              << ", tau_ff=" << parameters.torque_ff_nm << " N·m\n"
              << "按 Ctrl-C 停止，停止后程序将发送失能命令。\n";

    while (stop_requested == 0) {
        next += period;
        ++cycles;

        const auto sent = motor.send_mit_realtime(command);
        if (!sent) {
            ++send_failures;
            ++consecutive_failures;
            if (consecutive_failures >= maximum_consecutive_failures) {
                std::cerr << "连续 MIT 发送失败，最后错误="
                          << arm_motor::error_message(sent.error().code) << '\n';
                return 1;
            }
        } else {
            consecutive_failures = 0;
        }

        const auto now = Clock::now();
        if (now >= next_print) {
            next_print = now + print_period;
            const auto state = motor.latest_state();
            if (!state || (state.value().valid_fields & arm_motor::state_position) == 0U) {
                std::cout << "反馈尚不可用, cycle=" << cycles
                          << ", send_fail=" << send_failures << '\n';
            } else {
                const auto& value = state.value();
                const double error_rad = target_position_rad - value.position_rad;
                // MIT 期望输出力矩：Kp 位置项 + Kd 速度项 + 固定前馈力矩。
                // 此处使用最近一帧反馈估算，便于和电机返回的实际力矩进行比较。
                const double expected_torque_nm =
                    parameters.kp * error_rad - parameters.kd * value.velocity_rad_s +
                    parameters.torque_ff_nm;

                std::cout << "q_ref=" << arm_motor::rad_to_deg(target_position_rad)
                          << " deg, q=" << arm_motor::rad_to_deg(value.position_rad)
                          << " deg, error=" << arm_motor::rad_to_deg(error_rad) << " deg";
                if ((value.valid_fields & arm_motor::state_velocity) != 0U) {
                    std::cout << ", velocity=" << arm_motor::rad_to_deg(value.velocity_rad_s)
                              << " deg/s";
                }
                if ((value.valid_fields & arm_motor::state_torque) != 0U) {
                    std::cout << ", torque_expected=" << expected_torque_nm << " N·m"
                              << ", torque_actual=" << value.torque_nm << " N·m"
                              << ", torque_error=" << expected_torque_nm - value.torque_nm
                              << " N·m";
                } else {
                    std::cout << ", torque_expected=" << expected_torque_nm << " N·m"
                              << ", torque_actual=N/A, torque_error=N/A";
                }
                std::cout << '\n';

                if ((value.valid_fields & arm_motor::state_fault) != 0U && value.faults != 0U) {
                    std::cerr << "电机报告故障 0x" << std::hex << value.faults << std::dec << '\n';
                    return 1;
                }
            }
        }

        std::this_thread::sleep_until(next);
        if (Clock::now() > next + period) ++deadline_misses;
    }

    std::cout << "已收到停止信号，总周期=" << cycles << ", 发送失败=" << send_failures
              << ", 严重超期=" << deadline_misses << '\n';
    return 0;
}

bool valid_parameters(const HoldParameters& parameters) {
    return std::isfinite(parameters.kp) && std::isfinite(parameters.kd) &&
           std::isfinite(parameters.torque_ff_nm) && parameters.kp >= 0.0 &&
           parameters.kd >= 0.0;
}

} // namespace

int main(int argc, char** argv) {
#if EXAMPLE_KIND == 1
    if (argc < 7) {
        std::cerr << "用法: rmd_mit_hold_position <CAN接口> <ID> <峰值扭矩N·m> <Kp> <Kd> <tau_ff_N·m>\n";
        return 2;
    }
#else
    if (argc < 6) {
        std::cerr << "用法: ze300_mit_hold_position <CAN接口> <ID> <Kp> <Kd> <tau_ff_N·m>\n";
        return 2;
    }
#endif

    auto opened = open_bus(argc, argv);
    if (!opened) return print_error(opened.error());
    auto bus = std::move(opened).value();

#if EXAMPLE_KIND == 1
    const double peak_torque_nm = std::atof(argv[3]);
    const HoldParameters parameters{std::atof(argv[4]), std::atof(argv[5]), std::atof(argv[6])};
    if (!valid_parameters(parameters)) {
        std::cerr << "Kp、Kd 和 tau_ff 必须为有限数，且 Kp、Kd 不能为负。\n";
        return 2;
    }
    arm_motor::RmdMotor motor(*bus, motor_id(argc, argv), peak_torque_nm);
    DisableGuard<arm_motor::RmdMotor> guard(motor);
    auto position = motor.read_multi_turn_angle_rad();
    if (!position) return print_error(position.error());
    const double target_position_rad = position.value();
#else
    const HoldParameters parameters{std::atof(argv[3]), std::atof(argv[4]), std::atof(argv[5])};
    if (!valid_parameters(parameters)) {
        std::cerr << "Kp、Kd 和 tau_ff 必须为有限数，且 Kp、Kd 不能为负。\n";
        return 2;
    }
    arm_motor::Ze300Motor motor(*bus, motor_id(argc, argv));
    DisableGuard<arm_motor::Ze300Motor> guard(motor);
    auto limits = motor.read_mit_limits();
    if (!limits) return print_error(limits.error());
    auto state = motor.read_mit_state();
    if (!state) return print_error(state.error());
    const double target_position_rad = state.value().position_rad;
#endif

    // 先用编码函数的同一路径校验当前位置、增益和前馈力矩是否落在协议范围内。
    const arm_motor::MitCommand initial_command{target_position_rad, 0.0, parameters.kp,
                                                 parameters.kd, parameters.torque_ff_nm};
#if EXAMPLE_KIND == 1
    auto encoded = arm_motor::RmdMotor::encode_mit(initial_command, peak_torque_nm);
#else
    auto encoded = arm_motor::Ze300Motor::encode_mit(initial_command, limits.value());
#endif
    if (!encoded) {
        std::cerr << "MIT 参数或当前位置超出协议范围："
                  << arm_motor::error_message(encoded.error().code) << '\n';
        return 1;
    }

    if (!confirm_motion()) return 2;
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);
    return hold_position(motor, target_position_rad, parameters);
}
