#include "example_common.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <thread>

#ifndef EXAMPLE_KIND
#define EXAMPLE_KIND 1
#endif

namespace {

volatile std::sig_atomic_t stop_requested = 0;

extern "C" void handle_signal(int) { stop_requested = 1; }

struct SineParameters {
    double amplitude_rad{0.0};
    double period_s{0.0};
    double kp{0.0};
    double kd{0.0};
    double torque_ff_nm{0.0};
};

struct TrajectoryPoint {
    double position_rad{0.0};
    double velocity_rad_s{0.0};
};

TrajectoryPoint sine_point(double initial_position_rad, const SineParameters& parameters,
                           double elapsed_s) {
    const double omega = 2.0 * arm_motor::kPi / parameters.period_s;

    // 第一个周期使用三次 smoothstep 把振幅从 0 平滑增加到设定值。包络在起止点
    // 的一阶导数均为 0，因此启动时位置和速度不会发生阶跃；之后保持标准正弦轨迹。
    const double normalized = std::clamp(elapsed_s / parameters.period_s, 0.0, 1.0);
    const double envelope = normalized * normalized * (3.0 - 2.0 * normalized);
    const double envelope_rate = elapsed_s < parameters.period_s
                                     ? 6.0 * normalized * (1.0 - normalized) / parameters.period_s
                                     : 0.0;
    const double phase = omega * elapsed_s;

    return {initial_position_rad + parameters.amplitude_rad * envelope * std::sin(phase),
            parameters.amplitude_rad *
                (envelope_rate * std::sin(phase) + envelope * omega * std::cos(phase))};
}

bool valid_parameters(const SineParameters& parameters) {
    return std::isfinite(parameters.amplitude_rad) && parameters.amplitude_rad >= 0.0 &&
           std::isfinite(parameters.period_s) && parameters.period_s > 0.0 &&
           std::isfinite(parameters.kp) && parameters.kp >= 0.0 &&
           std::isfinite(parameters.kd) && parameters.kd >= 0.0 &&
           std::isfinite(parameters.torque_ff_nm);
}

template <typename Motor>
int track_sine(Motor& motor, double initial_position_rad, const SineParameters& parameters) {
    using Clock = std::chrono::steady_clock;
    using namespace std::chrono_literals;

    constexpr auto control_period = 2ms;
    constexpr auto print_period = 100ms;
    constexpr auto feedback_timeout = 100ms;
    constexpr std::uint64_t maximum_consecutive_send_failures = 3;

    const auto start = Clock::now();
    auto next_control = start;
    auto next_print = start;
    std::uint64_t cycles = 0;
    std::uint64_t send_failures = 0;
    std::uint64_t consecutive_send_failures = 0;
    std::uint64_t deadline_misses = 0;

    std::cout << std::fixed << std::setprecision(4)
              << "MIT初始位置=" << arm_motor::rad_to_deg(initial_position_rad)
              << " deg, 振幅=" << arm_motor::rad_to_deg(parameters.amplitude_rad)
              << " deg, 周期=" << parameters.period_s << " s, Kp=" << parameters.kp
              << ", Kd=" << parameters.kd << ", tau_ff=" << parameters.torque_ff_nm
              << " N·m\n按 Ctrl-C 停止，停止后程序将发送失能命令。\n";

    while (stop_requested == 0) {
        next_control += control_period;
        ++cycles;

        const auto before_send = Clock::now();
        const double elapsed_s = std::chrono::duration<double>(before_send - start).count();
        const auto reference = sine_point(initial_position_rad, parameters, elapsed_s);
        const arm_motor::MitCommand command{reference.position_rad, reference.velocity_rad_s,
                                            parameters.kp, parameters.kd,
                                            parameters.torque_ff_nm};

        const auto sent = motor.send_mit_realtime(command);
        if (!sent) {
            ++send_failures;
            ++consecutive_send_failures;
            if (consecutive_send_failures >= maximum_consecutive_send_failures) {
                std::cerr << "连续MIT发送失败，最后错误="
                          << arm_motor::error_message(sent.error().code) << '\n';
                return 1;
            }
        } else {
            consecutive_send_failures = 0;
        }

        const auto now = Clock::now();
        const auto state = motor.latest_state();
        if (!state || (state.value().valid_fields & arm_motor::state_position) == 0U) {
            std::cerr << "MIT位置反馈不可用\n";
            return 1;
        }
        const auto& value = state.value();
        if (now - value.timestamp > feedback_timeout) {
            std::cerr << "MIT反馈超过100ms未更新\n";
            return 1;
        }
        if ((value.valid_fields & arm_motor::state_fault) != 0U && value.faults != 0U) {
            std::cerr << "电机报告故障 0x" << std::hex << value.faults << std::dec << '\n';
            return 1;
        }

        if (now >= next_print) {
            next_print = now + print_period;
            const double position_error_rad = reference.position_rad - value.position_rad;
            const double velocity_error_rad_s = reference.velocity_rad_s - value.velocity_rad_s;
            const double expected_torque_nm = parameters.kp * position_error_rad +
                                              parameters.kd * velocity_error_rad_s +
                                              parameters.torque_ff_nm;

            std::cout << "t=" << elapsed_s
                      << " s, q_ref=" << arm_motor::rad_to_deg(reference.position_rad)
                      << " deg, q=" << arm_motor::rad_to_deg(value.position_rad)
                      << " deg, error=" << arm_motor::rad_to_deg(position_error_rad)
                      << " deg, v_ref=" << arm_motor::rad_to_deg(reference.velocity_rad_s)
                      << " deg/s";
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
                std::cout << ", torque_expected=" << expected_torque_nm
                          << " N·m, torque_actual=N/A, torque_error=N/A";
            }
            std::cout << '\n';
        }

        std::this_thread::sleep_until(next_control);
        if (Clock::now() > next_control + control_period) ++deadline_misses;
    }

    std::cout << "已收到停止信号，总周期=" << cycles << ", 发送失败=" << send_failures
              << ", 严重超期=" << deadline_misses << '\n';
    return 0;
}

} // namespace

int main(int argc, char** argv) {
#if EXAMPLE_KIND == 1
    if (argc < 9) {
        std::cerr << "用法: rmd_mit_sine_position <CAN接口> <ID> <峰值扭矩N·m> "
                     "<振幅deg> <周期s> <Kp> <Kd> <tau_ff_N·m>\n";
        return 2;
    }
#else
    if (argc < 8) {
        std::cerr << "用法: ze300_mit_sine_position <CAN接口> <ID> "
                     "<振幅deg> <周期s> <Kp> <Kd> <tau_ff_N·m>\n";
        return 2;
    }
#endif

    auto opened = open_bus(argc, argv);
    if (!opened) return print_error(opened.error());
    auto bus = std::move(opened).value();

#if EXAMPLE_KIND == 1
    const double peak_torque_nm = std::atof(argv[3]);
    const SineParameters parameters{arm_motor::deg_to_rad(std::atof(argv[4])),
                                    std::atof(argv[5]), std::atof(argv[6]),
                                    std::atof(argv[7]), std::atof(argv[8])};
    if (!valid_parameters(parameters)) {
        std::cerr << "振幅、周期、Kp、Kd和tau_ff参数无效\n";
        return 2;
    }
    if (!confirm_motion()) return 2;
    arm_motor::RmdMotor motor(*bus, motor_id(argc, argv), peak_torque_nm);
    DisableGuard<arm_motor::RmdMotor> guard(motor);
    // 零增益、零前馈命令不会主动产生力矩，用其回复取得与MIT命令相同坐标系的位置。
    auto initial_state = motor.command_mit({});
    if (!initial_state) return print_error(initial_state.error());
    const double initial_position_rad = initial_state.value().position_rad;

    // smoothstep 包络的最大变化率为 1.5/T，和正弦本身的 A*omega 一起做保守校验。
    const double maximum_velocity_rad_s = parameters.amplitude_rad *
        (2.0 * arm_motor::kPi + 1.5) / parameters.period_s;
    const arm_motor::MitCommand positive_limit{initial_position_rad + parameters.amplitude_rad,
                                               maximum_velocity_rad_s, parameters.kp,
                                               parameters.kd, parameters.torque_ff_nm};
    const arm_motor::MitCommand negative_limit{initial_position_rad - parameters.amplitude_rad,
                                               -maximum_velocity_rad_s, parameters.kp,
                                               parameters.kd, parameters.torque_ff_nm};
    auto positive_encoded = arm_motor::RmdMotor::encode_mit(positive_limit, peak_torque_nm);
    auto negative_encoded = arm_motor::RmdMotor::encode_mit(negative_limit, peak_torque_nm);
#else
    const SineParameters parameters{arm_motor::deg_to_rad(std::atof(argv[3])),
                                    std::atof(argv[4]), std::atof(argv[5]),
                                    std::atof(argv[6]), std::atof(argv[7])};
    if (!valid_parameters(parameters)) {
        std::cerr << "振幅、周期、Kp、Kd和tau_ff参数无效\n";
        return 2;
    }
    if (!confirm_motion()) return 2;
    arm_motor::Ze300Motor motor(*bus, motor_id(argc, argv));
    DisableGuard<arm_motor::Ze300Motor> guard(motor);
    auto limits = motor.read_mit_limits();
    if (!limits) return print_error(limits.error());
    auto initial_state = motor.command_mit({});
    if (!initial_state) return print_error(initial_state.error());
    const double initial_position_rad = initial_state.value().position_rad;

    const double maximum_velocity_rad_s = parameters.amplitude_rad *
        (2.0 * arm_motor::kPi + 1.5) / parameters.period_s;
    const arm_motor::MitCommand positive_limit{initial_position_rad + parameters.amplitude_rad,
                                               maximum_velocity_rad_s, parameters.kp,
                                               parameters.kd, parameters.torque_ff_nm};
    const arm_motor::MitCommand negative_limit{initial_position_rad - parameters.amplitude_rad,
                                               -maximum_velocity_rad_s, parameters.kp,
                                               parameters.kd, parameters.torque_ff_nm};
    auto positive_encoded = arm_motor::Ze300Motor::encode_mit(positive_limit, limits.value());
    auto negative_encoded = arm_motor::Ze300Motor::encode_mit(negative_limit, limits.value());
#endif

    if (!positive_encoded || !negative_encoded) {
        const auto error = !positive_encoded ? positive_encoded.error() : negative_encoded.error();
        std::cerr << "正弦轨迹的位置、速度或MIT参数超出协议范围："
                  << arm_motor::error_message(error.code) << '\n';
        return 1;
    }

    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);
    return track_sine(motor, initial_position_rad, parameters);
}
