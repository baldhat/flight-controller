#pragma once

#include "Controller.hpp"

// Hamilton quaternion. As an active rotation, it maps body FRD vectors to local NED.
struct Quaternion {
    float w = 1.0f;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    std::optional<Quaternion> normalized() const;
    Quaternion conjugate() const;
    Quaternion operator*(const Quaternion& rhs) const;
};

struct AttitudeSetpoint {
    std::optional<Quaternion> attitude;
    State body_rates{};
    float thrust = 0.0f;
};

class AttitudeController {
public:
    AttitudeController(float roll_pitch_gain, float yaw_gain,
                       float roll_pitch_rate_limit, float yaw_rate_limit);

    Input update(const Quaternion& attitude, const AttitudeSetpoint& setpoint) const;

private:
    float roll_pitch_gain_;
    float yaw_gain_;
    float roll_pitch_rate_limit_;
    float yaw_rate_limit_;
};

class AttitudeEstimator {
public:
    const std::optional<Quaternion>& attitude() const { return attitude_; }
    void reset() { attitude_.reset(); }

    // Gyro in rad/s, accelerometer specific force in m/s², both in body FRD.
    bool update(const State& rates, float acc_x, float acc_y, float acc_z, float dt);

private:
    std::optional<Quaternion> attitude_;
};
