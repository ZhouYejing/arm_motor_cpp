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
    arm_motor::Ze300Motor motor(*bus, motor_id(argc, argv));

#if EXAMPLE_KIND == 1
    auto value = motor.read_status();
    if (!value) return print_error(value.error());
    std::cout << "电压=" << value.value().bus_voltage_v << " V, 电流="
              << value.value().bus_current_a << " A, 温度=" << +value.value().temperature_c
              << " °C, 故障=0x" << std::hex << +value.value().faults << '\n';
#elif EXAMPLE_KIND == 2
    auto value = motor.read_position();
    if (!value) return print_error(value.error());
    std::cout << "多圈角度=" << arm_motor::rad_to_deg(value.value().total_rad()) << " deg\n";
#elif EXAMPLE_KIND == 3
    auto value = motor.disable();
    if (!value) return print_error(value.error());
    std::cout << "电机输出已关闭\n";
#elif EXAMPLE_KIND == 4
    if (!confirm_motion()) return 2;
    DisableGuard<arm_motor::Ze300Motor> guard(motor);
    const double velocity_deg_s = argc > 3 ? std::atof(argv[3]) : 5.0;
    auto value = motor.command_velocity(arm_motor::deg_to_rad(velocity_deg_s));
    if (!value) return print_error(value.error());
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
#elif EXAMPLE_KIND == 5
    if (!confirm_motion()) return 2;
    DisableGuard<arm_motor::Ze300Motor> guard(motor);
    const double position_deg = argc > 3 ? std::atof(argv[3]) : 5.0;
    auto value = motor.command_position({arm_motor::deg_to_rad(position_deg),
                                         arm_motor::deg_to_rad(10.0),
                                         arm_motor::PositionReference::absolute});
    if (!value) return print_error(value.error());
    std::this_thread::sleep_for(std::chrono::seconds(1));
#elif EXAMPLE_KIND == 6
    if (!confirm_motion()) return 2;
    DisableGuard<arm_motor::Ze300Motor> guard(motor);
    auto limits = motor.read_mit_limits();
    if (!limits) return print_error(limits.error());
    const double position_deg = argc > 3 ? std::atof(argv[3]) : 2.0;
    auto value = motor.command_mit({arm_motor::deg_to_rad(position_deg), 0.0, 10.0, 0.1, 0.0});
    if (!value) return print_error(value.error());
#endif
    return 0;
}
