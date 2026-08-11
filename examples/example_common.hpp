#pragma once

#include "arm_motor/arm_motor.hpp"

#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>

inline int print_error(const arm_motor::Error& error) {
    std::cerr << "失败: " << arm_motor::error_message(error.code)
              << " (errno=" << error.system_errno << ")\n";
    return 1;
}

inline bool confirm_motion() {
    // 故意要求完整单词而不是默认 y，降低误按回车启动运动的概率。
    std::cout << "警告：电机即将运动，请确认急停可用且机械臂无干涉。输入 RUN 继续: ";
    std::string answer;
    std::cin >> answer;
    return answer == "RUN";
}

inline arm_motor::Result<std::unique_ptr<arm_motor::CanBus>> open_bus(int argc, char** argv) {
    return arm_motor::CanBus::open(argc > 1 ? argv[1] : "can0");
}

inline std::uint8_t motor_id(int argc, char** argv) {
    const int value = argc > 2 ? std::atoi(argv[2]) : 1;
    return static_cast<std::uint8_t>(value);
}

template <typename Motor>
class DisableGuard {
public:
    explicit DisableGuard(Motor& motor) : motor_(motor) {}
    // 析构中采用不等待回复的尽力关断，保证异常返回时不会再次阻塞或抛出异常。
    ~DisableGuard() { (void)motor_.disable(false); }
private:
    Motor& motor_;
};
