#pragma once

#include "arm_motor/result.hpp"
#include "arm_motor/types.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace arm_motor {

/**
 * @brief Linux SocketCAN 总线所有者与回复路由器。
 *
 * 一个实例只打开一个 CAN 接口。后台线程是唯一接收者，避免多个电机对象分别 recv()
 * 导致取走彼此回复。同步事务在同一总线上串行执行；500Hz 路径应调用 send_realtime()。
 */
class CanBus {
public:
    using Callback = std::function<void(const CanFrame&)>;

    static Result<std::unique_ptr<CanBus>> open(const std::string& interface_name = "can0");
    ~CanBus();
    CanBus(const CanBus&) = delete;
    CanBus& operator=(const CanBus&) = delete;

    Result<void> send(const CanFrame& frame) noexcept;
    /// 单次非阻塞 write；TX 队列满时立即返回 would_block。
    Result<void> send_realtime(const CanFrame& frame) noexcept;
    Result<CanFrame> transact(const CanFrame& request, const ReplyMatcher& matcher,
                              std::chrono::milliseconds timeout = std::chrono::milliseconds(20));
    Result<CanFrame> transact_any(const CanFrame& request, const ReplyMatcher& first,
                                  const ReplyMatcher& second,
                                  std::chrono::milliseconds timeout = std::chrono::milliseconds(20));

    /// 注册主动上报回调。回调在接收线程执行，不得阻塞或修改订阅列表。
    std::uint64_t subscribe(Callback callback);
    void unsubscribe(std::uint64_t token) noexcept;
    void close() noexcept;
    bool is_open() const noexcept { return open_.load(std::memory_order_acquire); }
    std::uint64_t received_frames() const noexcept { return received_.load(); }
    std::uint64_t unmatched_frames() const noexcept { return unmatched_.load(); }

private:
    explicit CanBus(int fd) noexcept;
    void receive_loop() noexcept;
    static Result<void> validate_frame(const CanFrame& frame) noexcept;

    struct Subscription { std::uint64_t token; Callback callback; };
    struct Pending {
        ReplyMatcher matcher{};
        ReplyMatcher alternative{};
        bool has_alternative{false};
        CanFrame response{};
        bool active{false};
        bool ready{false};
    };

    int fd_{-1};
    std::atomic<bool> open_{false};
    std::thread receiver_;
    std::mutex transaction_mutex_;
    std::mutex pending_mutex_;
    std::condition_variable pending_cv_;
    Pending pending_{};
    std::mutex subscriptions_mutex_;
    std::vector<Subscription> subscriptions_;
    std::uint64_t next_token_{1};
    std::atomic<std::uint64_t> received_{0};
    std::atomic<std::uint64_t> unmatched_{0};
};

} // namespace arm_motor
