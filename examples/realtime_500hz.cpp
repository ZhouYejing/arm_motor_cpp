#include "example_common.hpp"

#include <algorithm>
#include <chrono>
#include <iostream>
#include <thread>
#include <vector>

int main(int argc, char** argv) {
    if (argc < 5) {
        std::cerr << "用法: realtime_500hz <rmd|ze300> <can接口> <ID> <持续秒数> [RMD峰值扭矩]\n";
        return 2;
    }
    auto opened = arm_motor::CanBus::open(argv[2]);
    if (!opened) return print_error(opened.error());
    auto bus = std::move(opened).value();
    const auto id = static_cast<std::uint8_t>(std::atoi(argv[3]));
    const int seconds = std::max(1, std::atoi(argv[4]));
    std::unique_ptr<arm_motor::IMotor> motor;
    if (std::string(argv[1]) == "rmd") {
        motor = std::make_unique<arm_motor::RmdMotor>(*bus, id, argc > 5 ? std::atof(argv[5]) : 120.0);
    } else {
        auto ze = std::make_unique<arm_motor::Ze300Motor>(*bus, id);
        auto limits = ze->read_mit_limits();
        if (!limits) return print_error(limits.error());
        motor = std::move(ze);
    }
    if (!confirm_motion()) return 2;
    const arm_motor::MitCommand command{}; // 零增益、零前馈，只用于通信实时性测量。
    // 使用绝对时间点 sleep_until，而不是每周期 sleep_for(2ms)。前者不会把每次执行耗时
    // 累积到后续周期，适合观察调度抖动和真实平均下发频率。
    const auto period = std::chrono::microseconds(2000);
    auto next = std::chrono::steady_clock::now();
    const std::uint64_t cycles = static_cast<std::uint64_t>(seconds) * 500U;
    std::uint64_t failed = 0, late = 0;
    std::chrono::nanoseconds maximum_lateness{};
    for (std::uint64_t i = 0; i < cycles; ++i) {
        next += period;
        const auto sent = motor->send_mit_realtime(command);
        if (!sent) ++failed;
        std::this_thread::sleep_until(next);
        const auto now = std::chrono::steady_clock::now();
        if (now > next + period) ++late;
        maximum_lateness = std::max(maximum_lateness,
                                    std::chrono::duration_cast<std::chrono::nanoseconds>(now - next));
    }
    (void)motor->disable(false);
    std::cout << "周期=" << cycles << ", 发送失败=" << failed << ", 严重超期=" << late
              << ", 最大唤醒延迟=" << static_cast<double>(maximum_lateness.count()) / 1000.0 << " us\n";
    return failed == 0 ? 0 : 1;
}
