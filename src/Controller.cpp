//
// Created by baldhat on 10/4/26.
//

#include "Controller.hpp"
#include <algorithm>
#include <iostream>


Controller::Controller(float rp_kp, float rp_ki, float rp_kd, float yaw_kp,  float yaw_ki, float yaw_kd) :
    rp_kp_(rp_kp), rp_ki_(rp_ki), rp_kd_(rp_kd), yaw_kp_(yaw_kp), yaw_ki_(yaw_ki), yaw_kd_(yaw_kd){}

void Controller::reset() {
    pitch_integral_ = 0;
    roll_integral_ = 0;
    yaw_integral_ = 0;
}

/**
 *
 * @param state angular velocities in FRD
 * @param input throttle and angular velocity setpoints
 * @param dt    elapsed time since the last update
 * @return
 *
 * Motor layout:
 *  2       0
 *      x
 *  1       3
 *
 *  2 and 3 cw
 *  0 and 1 ccw
 */
Command Controller::update(const State &state,
                           const Input &input,
                           float dt) {
    float pitch = state.omega_y;
    float roll = state.omega_x;
    float yaw = state.omega_z;
    std::int16_t motor0, motor1, motor2, motor3;

    std::int16_t throttle_command = static_cast<std::int16_t>(input.throttle);
    float roll_setpoint = input.roll;
    float pitch_setpoint = input.pitch;
    float yaw_setpoint = input.yaw;

    float pitch_error = pitch - pitch_setpoint;
    float roll_error = roll - roll_setpoint;
    float yaw_error = yaw - yaw_setpoint;



    if (!((pitch_integral_ > 500 && pitch_error > 0) || (pitch_integral_ < -500 && pitch_error < 0)))
        pitch_integral_ += pitch_error * dt;
    if (!((roll_integral_ > 500 && roll_error > 0) || (roll_integral_ < -500 && roll_error < 0)))
        roll_integral_ += roll_error * dt;
    if (!((yaw_integral_ > 500 && yaw_error > 0) || (yaw_integral_ < -500 && yaw_error < 0)))
        yaw_integral_ += yaw_error * dt;
    float pitch_derivative = (pitch - previous_pitch_) / dt;
    float roll_derivative = (roll - previous_roll_) / dt;
    float yaw_derivative = (yaw - previous_yaw_) / dt;
    float pitch_command = - (pitch_error * rp_kp_ + pitch_integral_ * rp_ki_ + pitch_derivative * rp_kd_);
    float roll_command = - (roll_error * rp_kp_ + roll_integral_ * rp_ki_ + roll_derivative * rp_kd_);
    float yaw_command = - (yaw_error * yaw_kp_ + yaw_integral_ * yaw_ki_ + yaw_derivative * yaw_kd_);
    previous_pitch_ = pitch;
    previous_roll_ = roll;
    previous_yaw_ = yaw;

    std::cout << "ERRORS: pitch(" << pitch_error << "), roll(" << roll_error << "), yaw(" << yaw_error << ")" << std::endl;
    std::cout << "VALUE: pitch(" << pitch << "), roll(" << roll << "), yaw(" << yaw << ")" << std::endl;
    std::cout << "SETPOINT: pitch(" << pitch_setpoint << "), roll(" << roll_setpoint << "), yaw(" << yaw_setpoint << ")" << std::endl;

    motor0 = static_cast<std::int16_t>( pitch_command - roll_command + yaw_command) + throttle_command;
    motor1 =  static_cast<std::int16_t>(-pitch_command + roll_command + yaw_command) + throttle_command;
    motor2 = static_cast<std::int16_t>(pitch_command + roll_command - yaw_command) + throttle_command;
    motor3 = static_cast<std::int16_t>( -pitch_command - roll_command - yaw_command) + throttle_command;


    std::cout << "COMMANDS: 0(" << motor0 << "), 1(" << motor1 << "), 2(" << motor2 << "), 3(" << motor3 << ")" << std::endl;

    motor0 = std::clamp(motor0, static_cast<std::int16_t>(1000), static_cast<std::int16_t>(2000));
    motor1 = std::clamp(motor1, static_cast<std::int16_t>(1000), static_cast<std::int16_t>(2000));
    motor2 = std::clamp(motor2, static_cast<std::int16_t>(1000), static_cast<std::int16_t>(2000));
    motor3 = std::clamp(motor3, static_cast<std::int16_t>(1000), static_cast<std::int16_t>(2000));
    return Command{motor0, motor1, motor2, motor3};
}