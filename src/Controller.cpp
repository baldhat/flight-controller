//
// Created by baldhat on 10/4/26.
//

#include "Controller.hpp"
#include <algorithm>


Controller::Controller(float rp_kp, float rp_ki, float rp_kd, float yaw_kp,  float yaw_ki, float yaw_kd) :
    rp_kp_(rp_kp), rp_ki_(rp_ki), rp_kd_(rp_kd), yaw_kp_(yaw_kp), yaw_ki_(yaw_ki), yaw_kd_(yaw_kd){}

void Controller::reset() {
    pitch_integral_ = 0;
    roll_integral_ = 0;
    yaw_integral_ = 0;
}

Command Controller::update(const State &state,
                           float dt) {
    float pitch = state.omega_y;
    float roll = state.omega_x;
    float yaw = state.omega_z;
    std::int16_t motor0, motor1, motor2, motor3;

    std::int16_t throttle_command = 1140;
    float roll_setpoint = 0.0;
    float pitch_setpoint = 0.0;
    float yaw_setpoint = 0.0;

    float pitch_error = pitch - pitch_setpoint;
    float roll_error = roll - roll_setpoint;
    float yaw_error = yaw - yaw_setpoint;

    pitch_integral_ += pitch_error;
    roll_integral_ += roll_error;
    yaw_integral_ += yaw_error;
    float pitch_derivative = (pitch - previous_pitch_) * dt;
    float roll_derivative = (roll - previous_roll_) * dt;
    float yaw_derivative = (yaw - previous_yaw_) * dt;
    float pitch_command = - (pitch_error * rp_kp_ + pitch_integral_ * rp_ki_ + pitch_derivative * rp_kd_);
    float roll_command = - (roll_error * rp_kp_ + roll_integral_ * rp_ki_ + roll_derivative * rp_kd_);
    float yaw_command = - (yaw_error * yaw_kp_ + yaw_integral_ * yaw_ki_ + yaw_derivative * yaw_kd_);
    previous_pitch_ = pitch;
    previous_roll_ = roll;
    previous_yaw_ = yaw;

    motor0 = static_cast<std::int16_t>( pitch_command - roll_command + yaw_command) + throttle_command;
    motor1 =  static_cast<std::int16_t>(-pitch_command + roll_command + yaw_command) + throttle_command;
    motor2 = static_cast<std::int16_t>(pitch_command + roll_command - yaw_command) + throttle_command;
    motor3 = static_cast<std::int16_t>( -pitch_command - roll_command - yaw_command) + throttle_command;

    motor0 = std::clamp(motor0, static_cast<std::int16_t>(1000), static_cast<std::int16_t>(2000));
    motor1 = std::clamp(motor1, static_cast<std::int16_t>(1000), static_cast<std::int16_t>(2000));
    motor2 = std::clamp(motor2, static_cast<std::int16_t>(1000), static_cast<std::int16_t>(2000));
    motor3 = std::clamp(motor3, static_cast<std::int16_t>(1000), static_cast<std::int16_t>(2000));
    return Command{motor0, motor1, motor2, motor3};
}