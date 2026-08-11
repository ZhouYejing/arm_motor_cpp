#include "arm_motor/can_bus.hpp"

#include <cerrno>
#include <cstring>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

namespace arm_motor {

Result<std::unique_ptr<CanBus>> CanBus::open(const std::string& interface_name) {
    // 使用接口名而不是 ifindex 作为公共参数，符合 can0/can1 的常见使用方式。
    // IFNAMSIZ 包含末尾 '\0'，因此等于或超过该长度的名称不能安全复制给 ioctl。
    if (interface_name.empty() || interface_name.size() >= IFNAMSIZ) {
        return Error{ErrorCode::invalid_argument};
    }
    // SOCK_NONBLOCK 在创建时一次设置，避免先创建阻塞 socket、再 fcntl 的竞态窗口。
    // 非阻塞属性对 500Hz 路径至关重要：内核 TX 队列满时必须把控制权交还调用者。
    const int fd = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK, CAN_RAW);
    if (fd < 0) return Error{ErrorCode::io_error, errno};

    ifreq ifr{};
    std::strncpy(ifr.ifr_name, interface_name.c_str(), IFNAMSIZ - 1U);
    if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        const int value = errno;
        ::close(fd);
        return Error{ErrorCode::io_error, value};
    }
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = ifr.ifr_ifindex;
    if (::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0) {
        const int value = errno;
        ::close(fd);
        return Error{ErrorCode::io_error, value};
    }
    return std::unique_ptr<CanBus>(new CanBus(fd));
}

CanBus::CanBus(int fd) noexcept : fd_(fd), open_(true), receiver_(&CanBus::receive_loop, this) {}

CanBus::~CanBus() { close(); }

Result<void> CanBus::validate_frame(const CanFrame& frame) noexcept {
    if (frame.id > CAN_SFF_MASK || frame.dlc == 0U || frame.dlc > CAN_MAX_DLEN) {
        return Error{ErrorCode::invalid_argument, 0, frame.id};
    }
    return {};
}

Result<void> CanBus::send_realtime(const CanFrame& frame) noexcept {
    const auto valid = validate_frame(frame);
    if (!valid) return valid.error();
    if (!is_open()) return Error{ErrorCode::bus_closed};
    // linux/can.h 的 can_frame 是固定大小 ABI 结构。即使 DLC 小于 8，write 也必须发送
    // 整个结构体；内核根据 can_dlc 决定线上实际数据长度。
    can_frame native{};
    native.can_id = frame.id;
    native.can_dlc = frame.dlc;
    std::memcpy(native.data, frame.data.data(), frame.dlc);
    const auto written = ::write(fd_, &native, sizeof(native));
    if (written == static_cast<ssize_t>(sizeof(native))) return {};
    // EAGAIN/EWOULDBLOCK/ENOBUFS 都表示当前无法入队，不应被包装成会重试或休眠的逻辑。
    // 上层可统计 would_block，并根据安全策略失能或丢弃本周期目标。
    if (written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS)) {
        return Error{ErrorCode::would_block, errno, frame.id, frame.data[0]};
    }
    return Error{ErrorCode::io_error, errno, frame.id, frame.data[0]};
}

Result<void> CanBus::send(const CanFrame& frame) noexcept { return send_realtime(frame); }

Result<CanFrame> CanBus::transact(const CanFrame& request, const ReplyMatcher& matcher,
                                  std::chrono::milliseconds timeout) {
    if (timeout.count() <= 0) return Error{ErrorCode::invalid_argument};
    // 当前经典 CAN 协议没有事务序号。同一时刻若存在两个可能匹配同一回复的请求，
    // 接收线程无法可靠判断归属，因此同步事务按总线串行化，并用 try_lock 立即报告 busy。
    std::unique_lock<std::mutex> transaction_lock(transaction_mutex_, std::try_to_lock);
    if (!transaction_lock.owns_lock()) return Error{ErrorCode::busy};
    {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        pending_.matcher = matcher;
        pending_.has_alternative = false;
        pending_.active = true;
        pending_.ready = false;
    }
    // 必须先登记 pending 再发送。若电机回复很快，反过来的顺序可能使接收线程在登记前
    // 就把合法回复当成主动帧处理，最终导致虚假的超时。
    const auto sent = send(request);
    if (!sent) {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        pending_.active = false;
        return sent.error();
    }
    std::unique_lock<std::mutex> lock(pending_mutex_);
    // 条件变量谓词同时观察总线关闭，确保析构/故障时调用者不必等满整个超时时间。
    const bool received = pending_cv_.wait_for(lock, timeout, [this] {
        return pending_.ready || !is_open();
    });
    if (!received || !pending_.ready) {
        pending_.active = false;
        return Error{is_open() ? ErrorCode::timeout : ErrorCode::bus_closed,
                     0, matcher.id, static_cast<std::uint8_t>(matcher.command < 0 ? 0 : matcher.command)};
    }
    const CanFrame response = pending_.response;
    pending_.active = false;
    pending_.ready = false;
    return response;
}

Result<CanFrame> CanBus::transact_any(const CanFrame& request, const ReplyMatcher& first,
                                      const ReplyMatcher& second,
                                      std::chrono::milliseconds timeout) {
    // RMD 修改 CAN ID 时，不同固件可能用旧 ID 或新 ID 回复。两个 matcher 共用一份
    // pending 槽，接收任意一个即完成事务，避免先等待旧 ID 导致新 ID 回复被错过。
    if (timeout.count() <= 0) return Error{ErrorCode::invalid_argument};
    std::unique_lock<std::mutex> transaction_lock(transaction_mutex_, std::try_to_lock);
    if (!transaction_lock.owns_lock()) return Error{ErrorCode::busy};
    {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        pending_.matcher = first;
        pending_.alternative = second;
        pending_.has_alternative = true;
        pending_.active = true;
        pending_.ready = false;
    }
    const auto sent = send(request);
    if (!sent) {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        pending_.active = false;
        return sent.error();
    }
    std::unique_lock<std::mutex> lock(pending_mutex_);
    const bool received = pending_cv_.wait_for(lock, timeout, [this] {
        return pending_.ready || !is_open();
    });
    if (!received || !pending_.ready) {
        pending_.active = false;
        return Error{is_open() ? ErrorCode::timeout : ErrorCode::bus_closed,
                     0, first.id, static_cast<std::uint8_t>(first.command < 0 ? 0 : first.command)};
    }
    const CanFrame response = pending_.response;
    pending_.active = false;
    pending_.ready = false;
    pending_.has_alternative = false;
    return response;
}

std::uint64_t CanBus::subscribe(Callback callback) {
    std::lock_guard<std::mutex> lock(subscriptions_mutex_);
    const auto token = next_token_++;
    subscriptions_.push_back({token, std::move(callback)});
    return token;
}

void CanBus::unsubscribe(std::uint64_t token) noexcept {
    std::lock_guard<std::mutex> lock(subscriptions_mutex_);
    for (auto it = subscriptions_.begin(); it != subscriptions_.end(); ++it) {
        if (it->token == token) {
            subscriptions_.erase(it);
            return;
        }
    }
}

void CanBus::close() noexcept {
    if (fd_ < 0) return;
    // 先发布关闭状态，再 shutdown 唤醒 poll。即使接收线程因 I/O 错误已自行退出，
    // 这里仍需 join 和 close fd，所以不能仅依赖 compare_exchange 成功与否。
    const bool was_open = open_.exchange(false, std::memory_order_acq_rel);
    if (was_open) ::shutdown(fd_, SHUT_RDWR);
    pending_cv_.notify_all();
    if (receiver_.joinable()) receiver_.join();
    ::close(fd_);
    fd_ = -1;
}

void CanBus::receive_loop() noexcept {
    // 该线程是 socket 的唯一读者。电机对象绝不能直接调用 read/recv，否则会破坏回复路由。
    while (is_open()) {
        pollfd descriptor{fd_, POLLIN, 0};
        const int polled = ::poll(&descriptor, 1, 50);
        if (polled < 0 && errno != EINTR) break;
        if (polled <= 0 || (descriptor.revents & POLLIN) == 0) continue;
        can_frame native{};
        const auto count = ::read(fd_, &native, sizeof(native));
        if (count != static_cast<ssize_t>(sizeof(native))) continue;
        // 本库只实现经典 CAN 标准数据帧。扩展帧、远程帧和内核错误帧均不进入电机协议层。
        if ((native.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0U) continue;
        CanFrame frame{};
        frame.id = native.can_id & CAN_SFF_MASK;
        frame.dlc = native.can_dlc;
        std::memcpy(frame.data.data(), native.data, frame.dlc);
        received_.fetch_add(1, std::memory_order_relaxed);

        // 同步 matcher 命中与主动订阅分发并不互斥：命中的运动回复也应更新 MotorState
        // 缓存，因此下方无论 matched 与否都会调用订阅者。
        bool matched = false;
        {
            std::lock_guard<std::mutex> lock(pending_mutex_);
            if (pending_.active && (pending_.matcher.matches(frame) ||
                                    (pending_.has_alternative && pending_.alternative.matches(frame)))) {
                pending_.response = frame;
                pending_.ready = true;
                matched = true;
            }
        }
        if (matched) pending_cv_.notify_one();

        if (!matched) unmatched_.fetch_add(1, std::memory_order_relaxed);
        // 订阅只在对象初始化/析构时修改；持锁调用可避免每帧复制 std::function 造成堆分配，
        // 同时保证电机析构返回后不会再收到回调。
        std::lock_guard<std::mutex> lock(subscriptions_mutex_);
        for (const auto& item : subscriptions_) item.callback(frame);
    }
    open_.store(false, std::memory_order_release);
    pending_cv_.notify_all();
}

} // namespace arm_motor
