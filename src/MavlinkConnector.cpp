#include "MavlinkConnector.hpp"
#include "IMUHandler.h"

#include <array>
#include <cmath>
#include "esp_err.h"

namespace {
constexpr std::int64_t setpoint_timeout_us = 250'000;
constexpr std::int64_t poll_timeout_us = 50'000;
constexpr std::int64_t heartbeat_period_us = 1'000'000;
constexpr std::int64_t imu_period_us = 10'000;
constexpr std::int64_t attitude_period_us = 40'000;
constexpr std::uint16_t imu_fields = HIGHRES_IMU_UPDATED_XACC | HIGHRES_IMU_UPDATED_YACC
    | HIGHRES_IMU_UPDATED_ZACC | HIGHRES_IMU_UPDATED_XGYRO | HIGHRES_IMU_UPDATED_YGYRO
    | HIGHRES_IMU_UPDATED_ZGYRO;

bool addressed_to_us(std::uint8_t system, std::uint8_t component) {
    return (system == 0 || system == MavlinkConnector::system_id)
        && (component == 0 || component == MavlinkConnector::component_id);
}
}

MavlinkConnector::MavlinkConnector(uart_port_t port) : port_(port) {
    // The console already owns the pin routing. Read raw bytes to bypass VFS newline translation.
    uart_config_t config{};
    config.baud_rate = baud_rate;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_param_config(port_, &config));
    ESP_ERROR_CHECK(uart_driver_install(port_, 4096, 2048, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_flush_input(port_));
}

MavlinkConnector::~MavlinkConnector() {
    uart_driver_delete(port_);
}

void MavlinkConnector::disarm() {
    armed_ = false;
    setpoint_.reset();
}

const AttitudeSetpoint* MavlinkConnector::activeSetpoint() const {
    return armed_ && setpoint_ ? &*setpoint_ : nullptr;
}

std::optional<MavlinkConnector::Calibration> MavlinkConnector::pendingCalibration() const {
    if (calibration_) {
        return calibration_->mode;
    }
    return std::nullopt;
}

void MavlinkConnector::finishCalibration(bool success, std::int64_t now_us) {
    if (calibration_) {
        // Drop setpoints and commands queued while the IMU was being sampled.
        rx_status_ = {};
        uart_flush_input(port_);
        last_poll_us_ = now_us;
        sendAck(MAV_CMD_PREFLIGHT_CALIBRATION, success ? MAV_RESULT_ACCEPTED : MAV_RESULT_FAILED,
            calibration_->system, calibration_->component);
        calibration_.reset();
    }
}

void MavlinkConnector::poll(std::int64_t now_us, bool can_arm) {
    if (last_poll_us_ != 0 && now_us - last_poll_us_ >= poll_timeout_us) {
        // Queued UART bytes may predate the control loop stall.
        disarm();
        rx_status_ = {};
        uart_flush_input(port_);
    }
    last_poll_us_ = now_us;

    if ((!can_arm && armed_) || (setpoint_ && now_us - setpoint_time_us_ >= setpoint_timeout_us)) {
        disarm();
    }

    std::array<std::uint8_t, 512> bytes;
    const int count = uart_read_bytes(port_, bytes.data(), bytes.size(), 0);
    if (count < 0) {
        disarm();
        return;
    }

    mavlink_message_t message{};
    for (int i = 0; i < count; ++i) {
        if (mavlink_parse_char_buffer(&rx_buffer_, &rx_status_, bytes[i], &message, nullptr)
            == MAVLINK_FRAMING_OK) {
            handleMessage(message, now_us, can_arm);
        }
    }

    if (now_us >= next_heartbeat_us_) {
        next_heartbeat_us_ = now_us + heartbeat_period_us;
        const std::uint8_t mode = MAV_MODE_FLAG_STABILIZE_ENABLED
            | (armed_ ? MAV_MODE_FLAG_SAFETY_ARMED : 0);
        mavlink_msg_heartbeat_pack_status(system_id, component_id, &tx_status_, &message,
            MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC, mode, 0, armed_ ? MAV_STATE_ACTIVE : MAV_STATE_STANDBY);
        send(message);
    }
}

void MavlinkConnector::publishImu(const IMUState& sample, std::int64_t now_us) {
    if (sample.micros <= 0 || now_us < next_imu_us_) {
        return;
    }
    // Keep the 100 Hz schedule through jitter and skip slots missed while blocked.
    next_imu_us_ = now_us - (now_us - next_imu_us_) % imu_period_us + imu_period_us;

    std::size_t free_bytes = 0;
    if (uart_get_tx_buffer_free_size(port_, &free_bytes) != ESP_OK
        || free_bytes < MAVLINK_MSG_ID_HIGHRES_IMU_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES) {
        return;
    }

    mavlink_highres_imu_t imu{};
    imu.time_usec = static_cast<std::uint64_t>(now_us);
    imu.xacc = sample.acc_x_f;
    imu.yacc = sample.acc_y_r;
    imu.zacc = sample.acc_z_d;
    imu.xgyro = sample.omega_x_f;
    imu.ygyro = sample.omega_y_r;
    imu.zgyro = sample.omega_z_d;
    imu.fields_updated = imu_fields;

    mavlink_message_t message{};
    mavlink_msg_highres_imu_encode_status(system_id, component_id, &tx_status_, &message, &imu);
    send(message);
}

void MavlinkConnector::publishAttitude(const Quaternion& attitude, const State& rates, std::int64_t now_us) {
    if (now_us < next_attitude_us_) {
        return;
    }
    next_attitude_us_ = now_us - (now_us - next_attitude_us_) % attitude_period_us + attitude_period_us;

    std::size_t free_bytes = 0;
    if (uart_get_tx_buffer_free_size(port_, &free_bytes) != ESP_OK
        || free_bytes < MAVLINK_MSG_ID_ATTITUDE_QUATERNION_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES) {
        return;
    }

    mavlink_attitude_quaternion_t sample{};
    sample.time_boot_ms = static_cast<std::uint32_t>(now_us / 1'000);
    sample.q1 = attitude.w;
    sample.q2 = attitude.x;
    sample.q3 = attitude.y;
    sample.q4 = attitude.z;
    sample.rollspeed = rates.omega_x;
    sample.pitchspeed = rates.omega_y;
    sample.yawspeed = rates.omega_z;
    mavlink_message_t message{};
    mavlink_msg_attitude_quaternion_encode_status(system_id, component_id, &tx_status_, &message, &sample);
    send(message);
}

void MavlinkConnector::handleMessage(const mavlink_message_t& message, std::int64_t now_us, bool can_arm) {
    // This local UART link uses unsigned MAVLink. No signing key is provisioned.
    if (message.sysid == 0 || (message.incompat_flags & MAVLINK_IFLAG_SIGNED) != 0) {
        return;
    }

    switch (message.msgid) {
    case MAVLINK_MSG_ID_SET_ATTITUDE_TARGET:
        receiveSetpoint(message, now_us);
        break;
    case MAVLINK_MSG_ID_COMMAND_LONG:
        receiveCommand(message, can_arm);
        break;
    }
}

void MavlinkConnector::receiveSetpoint(const mavlink_message_t& message, std::int64_t now_us) {
    if (calibration_ || (armed_ && (message.sysid != source_system_ || message.compid != source_component_))) {
        return;
    }

    mavlink_set_attitude_target_t target{};
    mavlink_msg_set_attitude_target_decode(&message, &target);
    const auto mask = target.type_mask;
    constexpr auto rate_ignore_mask = ATTITUDE_TARGET_TYPEMASK_BODY_ROLL_RATE_IGNORE
        | ATTITUDE_TARGET_TYPEMASK_BODY_PITCH_RATE_IGNORE | ATTITUDE_TARGET_TYPEMASK_BODY_YAW_RATE_IGNORE;
    if (!addressed_to_us(target.target_system, target.target_component)
        || (mask & (ATTITUDE_TARGET_TYPEMASK_THROTTLE_IGNORE | ATTITUDE_TARGET_TYPEMASK_THRUST_BODY_SET))
        || !(target.thrust >= 0.0f && target.thrust <= 1.0f)) {
        return;
    }

    AttitudeSetpoint setpoint{};
    if ((mask & ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE) == 0) {
        setpoint.attitude = Quaternion{target.q[0], target.q[1], target.q[2], target.q[3]}.normalized();
        if (!setpoint.attitude) {
            return;
        }
    } else if ((mask & rate_ignore_mask) == rate_ignore_mask) {
        return;
    }

    setpoint.body_rates = {
        (mask & ATTITUDE_TARGET_TYPEMASK_BODY_ROLL_RATE_IGNORE) ? 0.0f : target.body_roll_rate,
        (mask & ATTITUDE_TARGET_TYPEMASK_BODY_PITCH_RATE_IGNORE) ? 0.0f : target.body_pitch_rate,
        (mask & ATTITUDE_TARGET_TYPEMASK_BODY_YAW_RATE_IGNORE) ? 0.0f : target.body_yaw_rate,
    };
    if (!std::isfinite(setpoint.body_rates.omega_x) || !std::isfinite(setpoint.body_rates.omega_y)
        || !std::isfinite(setpoint.body_rates.omega_z)) {
        return;
    }

    setpoint.thrust = target.thrust;
    setpoint_ = setpoint;
    setpoint_time_us_ = now_us;
    source_system_ = message.sysid;
    source_component_ = message.compid;
}

void MavlinkConnector::receiveCommand(const mavlink_message_t& message, bool can_arm) {
    mavlink_command_long_t command{};
    mavlink_msg_command_long_decode(&message, &command);
    if (!addressed_to_us(command.target_system, command.target_component)) {
        return;
    }

    const bool same_source = message.sysid == source_system_ && message.compid == source_component_;
    MAV_RESULT result = MAV_RESULT_UNSUPPORTED;
    if (command.command == MAV_CMD_COMPONENT_ARM_DISARM) {
        if (command.param1 == 0.0f) {
            disarm();
            result = MAV_RESULT_ACCEPTED;
        } else if (command.param1 != 1.0f || command.param2 != 0.0f) {
            result = MAV_RESULT_DENIED;
        } else if (armed_) {
            result = same_source ? MAV_RESULT_ACCEPTED : MAV_RESULT_DENIED;
        } else if (can_arm && !calibration_ && same_source && setpoint_ && setpoint_->thrust == 0.0f) {
            armed_ = true;
            ++arm_count_;
            result = MAV_RESULT_ACCEPTED;
        } else {
            result = MAV_RESULT_TEMPORARILY_REJECTED;
        }
    } else if (command.command == MAV_CMD_PREFLIGHT_CALIBRATION) {
        const bool gyro = command.param1 == 1.0f && command.param5 == 0.0f;
        const bool level = command.param1 == 0.0f
            && command.param5 == static_cast<float>(PREFLIGHT_CALIBRATION_ACCELEROMETER_TRIM);
        const bool other = command.param2 != 0.0f || command.param3 != 0.0f || command.param4 != 0.0f
            || command.param6 != 0.0f || command.param7 != 0.0f;
        if (armed_ || calibration_) {
            result = MAV_RESULT_TEMPORARILY_REJECTED;
        } else if ((gyro || level) && !other) {
            disarm();
            calibration_ = {gyro ? Calibration::Gyroscope : Calibration::LevelImu,
                            message.sysid, message.compid};
            result = MAV_RESULT_IN_PROGRESS;
        }
    }

    sendAck(command.command, result, message.sysid, message.compid);
}

void MavlinkConnector::sendAck(std::uint16_t command, MAV_RESULT result,
                              std::uint32_t system, std::uint8_t component) {
    mavlink_message_t ack{};
    mavlink_msg_command_ack_pack_status(system_id, component_id, &tx_status_, &ack,
        command, result, 0, 0, system, component);
    send(ack);
}

void MavlinkConnector::send(const mavlink_message_t& message) {
    std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> buffer;
    const auto length = mavlink_msg_to_send_buffer(buffer.data(), &message);
    uart_write_bytes(port_, buffer.data(), length);
}
