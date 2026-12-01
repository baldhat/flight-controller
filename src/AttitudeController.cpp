#include "AttitudeController.hpp"

#include <algorithm>
#include <cmath>

namespace {
constexpr float gravity = 9.80665f;
constexpr float tilt_correction_gain = 2.0f;
}

std::optional<Quaternion> Quaternion::normalized() const {
    const float norm_squared = w*w + x*x + y*y + z*z;
    if (!std::isfinite(norm_squared) || norm_squared < 1e-12f) {
        return std::nullopt;
    }

    const float inverse_norm = 1.0f / std::sqrt(norm_squared);
    return Quaternion{w * inverse_norm, x * inverse_norm, y * inverse_norm, z * inverse_norm};
}

Quaternion Quaternion::conjugate() const {
    return {w, -x, -y, -z};
}

Quaternion Quaternion::operator*(const Quaternion& rhs) const {
    return {
        w*rhs.w - x*rhs.x - y*rhs.y - z*rhs.z,
        w*rhs.x + x*rhs.w + y*rhs.z - z*rhs.y,
        w*rhs.y - x*rhs.z + y*rhs.w + z*rhs.x,
        w*rhs.z + x*rhs.y - y*rhs.x + z*rhs.w,
    };
}

AttitudeController::AttitudeController(float roll_pitch_gain, float yaw_gain,
                                       float roll_pitch_rate_limit, float yaw_rate_limit)
    : roll_pitch_gain_(roll_pitch_gain), yaw_gain_(yaw_gain),
      roll_pitch_rate_limit_(roll_pitch_rate_limit), yaw_rate_limit_(yaw_rate_limit) {}

Input AttitudeController::update(const Quaternion& attitude, const AttitudeSetpoint& setpoint) const {
    State rates = setpoint.body_rates;
    if (setpoint.attitude) {
        const Quaternion error = attitude.conjugate() * *setpoint.attitude;
        // The vector part gives the error in the current body frame.
        const float shortest_arc = std::copysign(2.0f, error.w);
        rates.omega_x += roll_pitch_gain_ * shortest_arc * error.x;
        rates.omega_y += roll_pitch_gain_ * shortest_arc * error.y;
        rates.omega_z += yaw_gain_ * shortest_arc * error.z;
    }

    const float throttle = Controller::minimum_pwm
        + setpoint.thrust * (Controller::maximum_pwm - Controller::minimum_pwm);
    return {
        std::clamp(rates.omega_z, -yaw_rate_limit_, yaw_rate_limit_),
        throttle,
        std::clamp(rates.omega_x, -roll_pitch_rate_limit_, roll_pitch_rate_limit_),
        std::clamp(rates.omega_y, -roll_pitch_rate_limit_, roll_pitch_rate_limit_),
    };
}

bool AttitudeEstimator::update(const State& rates, float acc_x, float acc_y, float acc_z, float dt) {
    if (!(dt > 0.0f && dt <= Controller::max_dt_seconds)
        || !std::isfinite(rates.omega_x) || !std::isfinite(rates.omega_y) || !std::isfinite(rates.omega_z)) {
        reset();
        return false;
    }

    const float magnitude = std::sqrt(acc_x*acc_x + acc_y*acc_y + acc_z*acc_z);
    const bool gravity_observable = magnitude >= 0.8f * gravity && magnitude <= 1.2f * gravity;
    if (!attitude_) {
        if (!gravity_observable) {
            return false;
        }

        // At rest the accelerometer points up. Initialize tilt and use the boot heading as yaw zero.
        const float half_roll = 0.5f * std::atan2(-acc_y, -acc_z);
        const float half_pitch = 0.5f * std::atan2(acc_x, std::hypot(acc_y, acc_z));
        const float cr = std::cos(half_roll);
        const float sr = std::sin(half_roll);
        const float cp = std::cos(half_pitch);
        const float sp = std::sin(half_pitch);
        attitude_ = Quaternion{cp*cr, cp*sr, sp*cr, -sp*sr};
        return true;
    }

    const Quaternion q = *attitude_;
    State corrected_rates = rates;
    if (gravity_observable) {
        const float measured_x = -acc_x / magnitude;
        const float measured_y = -acc_y / magnitude;
        const float measured_z = -acc_z / magnitude;
        const float predicted_x = 2.0f * (q.x*q.z - q.w*q.y);
        const float predicted_y = 2.0f * (q.y*q.z + q.w*q.x);
        const float predicted_z = 1.0f - 2.0f * (q.x*q.x + q.y*q.y);
        corrected_rates.omega_x += tilt_correction_gain * (measured_y*predicted_z - measured_z*predicted_y);
        corrected_rates.omega_y += tilt_correction_gain * (measured_z*predicted_x - measured_x*predicted_z);
        corrected_rates.omega_z += tilt_correction_gain * (measured_x*predicted_y - measured_y*predicted_x);
    }

    const Quaternion derivative = q * Quaternion{0.0f, corrected_rates.omega_x,
                                                        corrected_rates.omega_y, corrected_rates.omega_z};
    const float half_dt = 0.5f * dt;
    attitude_ = Quaternion{q.w + derivative.w * half_dt, q.x + derivative.x * half_dt,
                            q.y + derivative.y * half_dt, q.z + derivative.z * half_dt}.normalized();
    return attitude_.has_value();
}
