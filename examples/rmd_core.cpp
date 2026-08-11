#include "example_common.hpp"

#include <chrono>
#include <thread>

#ifndef EXAMPLE_KIND
#define EXAMPLE_KIND 1
#endif

int main(int argc, char** argv) {
    auto opened = open_bus(argc, argv);
    if (!opened) return print_error(opened.error());
    auto bus = std::move(opened).value();
    const double peak_torque_nm = argc > 3 ? std::atof(argv[3]) : 120.0;
    arm_motor::RmdMotor motor(*bus, motor_id(argc, argv), peak_torque_nm);

#if EXAMPLE_KIND == 1
    auto value = motor.read_status1();
    if (!value) return print_error(value.error());
    std::cout << "电机温度=" << +value.value().motor_temperature_c << " °C, 电压="
              << value.value().voltage_v << " V, 故障=0x" << std::hex
              << value.value().error_flags << '\n';
#elif EXAMPLE_KIND == 2
    auto value = motor.read_status2();
    if (!value) return print_error(value.error());
    std::cout << "温度=" << +value.value().temperature_c << " °C, 电流="
              << value.value().torque_current_a << " A, 速度="
              << arm_motor::rad_to_deg(value.value().speed_rad_s) << " deg/s\n";
#elif EXAMPLE_KIND == 3
    auto value = motor.read_status3();
    if (!value) return print_error(value.error());
    std::cout << "A/B/C 相电流=" << value.value().phase_a_current_a << "/"
              << value.value().phase_b_current_a << "/" << value.value().phase_c_current_a << " A\n";
#elif EXAMPLE_KIND == 4
    auto value = motor.read_multi_turn_angle_rad();
    if (!value) return print_error(value.error());
    std::cout << "多圈角度=" << arm_motor::rad_to_deg(value.value()) << " deg\n";
#elif EXAMPLE_KIND == 5
    auto value = motor.disable();
    if (!value) return print_error(value.error());
    std::cout << "电机输出已关闭\n";
#elif EXAMPLE_KIND == 6
    if (!confirm_motion()) return 2;
    DisableGuard<arm_motor::RmdMotor> guard(motor);
    const double velocity_deg_s = argc > 4 ? std::atof(argv[4]) : 5.0;
    auto value = motor.command_velocity(arm_motor::deg_to_rad(velocity_deg_s));
    if (!value) return print_error(value.error());
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
#elif EXAMPLE_KIND == 7
    if (!confirm_motion()) return 2;
    DisableGuard<arm_motor::RmdMotor> guard(motor);
    const double position_deg = argc > 4 ? std::atof(argv[4]) : 5.0;
    auto value = motor.command_position({arm_motor::deg_to_rad(position_deg),
                                         arm_motor::deg_to_rad(10.0),
                                         arm_motor::PositionReference::absolute});
    if (!value) return print_error(value.error());
    std::this_thread::sleep_for(std::chrono::seconds(1));
#elif EXAMPLE_KIND == 8
    if (!confirm_motion()) return 2;
    DisableGuard<arm_motor::RmdMotor> guard(motor);
    const double position_deg = argc > 4 ? std::atof(argv[4]) : 2.0;
    auto value = motor.command_mit({arm_motor::deg_to_rad(position_deg), 0.0, 10.0, 0.5, 0.0});
    if (!value) return print_error(value.error());
#endif
    return 0;
}
