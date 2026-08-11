#pragma once

#include "arm_motor/result.hpp"
#include "arm_motor/types.hpp"

#include <cstdint>

namespace arm_motor {

/** 两类电机共同具备的 SI 单位底层控制接口。族特有配置由派生类公开。 */
class IMotor {
public:
    virtual ~IMotor() = default;
    virtual MotorFamily family() const noexcept = 0;
    virtual std::uint8_t id() const noexcept = 0;
    virtual Capabilities capabilities() const noexcept = 0;
    /// 同步读取可获得的主要状态并合并为 MotorState；可能产生多个 CAN 请求。
    virtual Result<MotorState> read_state() = 0;
    /// wait_reply=false 用于异常退出的尽力关断，调用后不能证明设备确已关断。
    virtual Result<void> disable(bool wait_reply = true) = 0;
    /// 目标力矩，单位 N·m。具体协议可能通过 MIT 前馈或力矩常数换算实现。
    virtual Result<MotorState> command_torque(double torque_nm) = 0;
    /// 速度闭环目标，单位 rad/s。
    virtual Result<MotorState> command_velocity(double velocity_rad_s) = 0;
    /// 常规位置闭环；最大速度必须为正且有限。
    virtual Result<MotorState> command_position(const PositionCommand& command) = 0;
    /// 发送 MIT 命令并同步等待一帧 MIT 状态反馈。
    virtual Result<MotorState> command_mit(const MitCommand& command) = 0;
    /// 仅发送 MIT 帧，不等待回复；调用 latest_state() 获取异步反馈。
    virtual Result<void> send_mit_realtime(const MitCommand& command) noexcept = 0;
    /// 返回接收线程最近合并的快照；尚未收到任何状态时返回 not_initialized。
    virtual Result<MotorState> latest_state() const = 0;
};

} // namespace arm_motor
