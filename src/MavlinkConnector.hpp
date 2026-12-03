#pragma once

#include "AttitudeController.hpp"

#include <common/mavlink.h>
#include "driver/uart.h"

struct IMUState;

class MavlinkConnector {
public:
    enum class Calibration { Gyroscope, LevelImu };

#ifdef MAVLINK_UART_BAUD_RATE
    static constexpr int baud_rate = MAVLINK_UART_BAUD_RATE;
#else
    static constexpr int baud_rate = 2'000'000;
#endif
    static constexpr std::uint8_t system_id = 1;
    static constexpr std::uint8_t component_id = MAV_COMP_ID_AUTOPILOT1;

    explicit MavlinkConnector(uart_port_t port);
    MavlinkConnector(const MavlinkConnector&) = delete;
    MavlinkConnector& operator=(const MavlinkConnector&) = delete;
    ~MavlinkConnector();

    void poll(std::int64_t now_us, bool can_arm);
    void publishImu(const IMUState& sample, std::int64_t now_us);
    void publishAttitude(const Quaternion& attitude, const State& rates, std::int64_t now_us);
    void disarm();
    const AttitudeSetpoint* activeSetpoint() const;
    std::uint32_t armCount() const { return arm_count_; }
    std::optional<Calibration> pendingCalibration() const;
    void finishCalibration(bool success, std::int64_t now_us);

private:
    struct CalibrationRequest {
        Calibration mode;
        std::uint32_t system;
        std::uint8_t component;
    };

    void handleMessage(const mavlink_message_t& message, std::int64_t now_us, bool can_arm);
    void receiveSetpoint(const mavlink_message_t& message, std::int64_t now_us);
    void receiveCommand(const mavlink_message_t& message, bool can_arm);
    void sendAck(std::uint16_t command, MAV_RESULT result,
                 std::uint32_t system, std::uint8_t component);
    void send(const mavlink_message_t& message);

    uart_port_t port_;
    mavlink_message_t rx_buffer_{};
    mavlink_status_t rx_status_{};
    mavlink_status_t tx_status_{};
    std::optional<AttitudeSetpoint> setpoint_;
    std::optional<CalibrationRequest> calibration_;
    std::int64_t setpoint_time_us_ = 0;
    std::int64_t last_poll_us_ = 0;
    std::int64_t next_heartbeat_us_ = 0;
    std::int64_t next_imu_us_ = 0;
    std::int64_t next_attitude_us_ = 0;
    std::uint32_t arm_count_ = 0;
    std::uint32_t source_system_ = 0;
    std::uint8_t source_component_ = 0;
    bool armed_ = false;
};
