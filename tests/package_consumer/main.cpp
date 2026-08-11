#include <arm_motor/arm_motor.hpp>

#include <cmath>

int main() {
    // 若头文件安装、命名空间或传递编译特性有问题，该下游目标会在编译阶段失败。
    return std::abs(arm_motor::rad_to_deg(arm_motor::kPi) - 180.0) < 1e-12 ? 0 : 1;
}
