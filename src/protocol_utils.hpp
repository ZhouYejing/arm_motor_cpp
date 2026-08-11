#pragma once

#include "arm_motor/result.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace arm_motor::detail {

/**
 * 按协议小端序读取整数或 IEEE-754 浮点数。
 * 使用 memcpy 而不是 reinterpret_cast，避免未对齐访问和严格别名规则导致的未定义行为。
 */
template <typename T>
T load_le(const std::uint8_t* data) noexcept {
    static_assert(std::is_integral<T>::value || std::is_floating_point<T>::value, "numeric only");
    std::array<std::uint8_t, sizeof(T)> bytes{};
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    std::memcpy(bytes.data(), data, sizeof(T));
#else
    for (std::size_t i = 0; i < sizeof(T); ++i) bytes[i] = data[sizeof(T) - 1U - i];
#endif
    T value{};
    std::memcpy(&value, bytes.data(), sizeof(T));
    return value;
}

template <typename T>
void store_le(std::uint8_t* data, T value) noexcept {
    std::array<std::uint8_t, sizeof(T)> bytes{};
    std::memcpy(bytes.data(), &value, sizeof(T));
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    std::memcpy(data, bytes.data(), sizeof(T));
#else
    for (std::size_t i = 0; i < sizeof(T); ++i) data[i] = bytes[sizeof(T) - 1U - i];
#endif
}

inline bool finite(double value) noexcept { return std::isfinite(value); }

inline Result<std::uint32_t> float_to_uint(double value, double low, double high,
                                           unsigned bits) noexcept {
    // MIT 把有符号物理区间线性平移到无符号整数区间。采用 llround 使中点 0 尽可能
    // 映射到编码中点，并在解码后保持量化误差关于零近似对称。
    if (!finite(value)) return Error{ErrorCode::invalid_argument};
    if (value < low || value > high || low >= high || bits == 0U || bits > 31U) {
        return Error{ErrorCode::out_of_range};
    }
    const auto maximum = (std::uint32_t{1} << bits) - 1U;
    return static_cast<std::uint32_t>(std::llround((value - low) * maximum / (high - low)));
}

inline double uint_to_float(std::uint32_t value, double low, double high,
                            unsigned bits) noexcept {
    const auto maximum = (std::uint32_t{1} << bits) - 1U;
    return static_cast<double>(value) * (high - low) / maximum + low;
}

} // namespace arm_motor::detail
