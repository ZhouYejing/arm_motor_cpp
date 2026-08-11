#pragma once

#include <cstdint>
#include <optional>
#include <string_view>
#include <utility>

namespace arm_motor {

/**
 * @brief 库内统一错误分类。
 *
 * 错误码只描述稳定、可供程序判断的类别；Linux errno、CAN ID 和命令字保存在 Error 中，
 * 便于日志定位。库不通过字符串传递错误，避免 500Hz 控制路径发生堆内存分配。
 */
enum class ErrorCode : std::uint8_t {
    ok = 0,
    invalid_argument,
    out_of_range,
    unsupported,
    not_initialized,
    bus_closed,
    io_error,
    would_block,
    timeout,
    protocol_error,
    device_fault,
    busy,
};

struct Error {
    /// 稳定错误类别；ok 表示没有错误。
    ErrorCode code{ErrorCode::ok};
    /// 由 socket/ioctl/write 等系统调用返回的 errno；非系统错误时为 0。
    int system_errno{0};
    /// 发生错误的标准 CAN ID；与具体帧无关时为 0。
    std::uint32_t can_id{0};
    /// 发生错误的协议命令字；MIT 等无命令字帧可为 0。
    std::uint8_t command{0};

    constexpr explicit operator bool() const noexcept { return code != ErrorCode::ok; }
};

constexpr std::string_view error_message(ErrorCode code) noexcept {
    switch (code) {
    case ErrorCode::ok: return "成功";
    case ErrorCode::invalid_argument: return "参数无效";
    case ErrorCode::out_of_range: return "参数超出协议范围";
    case ErrorCode::unsupported: return "设备不支持该能力";
    case ErrorCode::not_initialized: return "设备尚未初始化";
    case ErrorCode::bus_closed: return "CAN 总线已关闭";
    case ErrorCode::io_error: return "CAN 输入输出错误";
    case ErrorCode::would_block: return "CAN 发送队列已满";
    case ErrorCode::timeout: return "等待电机回复超时";
    case ErrorCode::protocol_error: return "电机回复不符合协议";
    case ErrorCode::device_fault: return "电机报告故障";
    case ErrorCode::busy: return "相同回复事务正在执行";
    }
    return "未知错误";
}

template <typename T>
class Result {
public:
    /// 成功结果直接拥有返回值，也支持 std::unique_ptr 等只移动类型。
    Result(T value) : value_(std::move(value)) {}
    /// 失败结果不构造 T，调用者应先检查 operator bool()。
    Result(Error error) : error_(error) {}

    explicit operator bool() const noexcept { return value_.has_value(); }
    T& value() & { return *value_; }
    const T& value() const& { return *value_; }
    T&& value() && { return std::move(*value_); }
    Error error() const noexcept { return value_ ? Error{} : error_; }

private:
    std::optional<T> value_;
    Error error_{};
};

template <>
class Result<void> {
public:
    Result() = default;
    Result(Error error) : error_(error) {}
    explicit operator bool() const noexcept { return !error_; }
    Error error() const noexcept { return error_; }

private:
    Error error_{};
};

} // namespace arm_motor
