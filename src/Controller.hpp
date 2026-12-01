//
// Created by baldhat on 10/4/26.
//

#ifndef CONTROLLER_CONTROLLER_H
#define CONTROLLER_CONTROLLER_H

#include <array>
#include <cstdint>
#include <optional>
#include "Input.hpp"

struct State
{
    float omega_x;
    float omega_y;
    float omega_z;
};

struct Command {
    std::int32_t motor1_pwm;
    std::int32_t motor2_pwm;
    std::int32_t motor3_pwm;
    std::int32_t motor4_pwm;
};

class Controller {
public:
    static constexpr std::int32_t minimum_pwm = 1000;
    static constexpr std::int32_t maximum_pwm = 2000;
    static constexpr float max_dt_seconds = 0.05f;

    Controller() = delete;
    Controller(float rp_kp, float rp_ki, float rp_kd, float yaw_kp,  float yaw_ki, float yaw_kd);

    void reset();

    // FRD gyro rates and setpoints in rad/s, collective on the PWM scale, and dt in seconds.
    std::optional<Command> tryUpdate(const State& state, const Input& input, float dt);
    Command update(const State& state, const Input& input, float dt);

private:
    void invalidateDerivative();

    struct Axis {
        double kp;
        double ki;
        double kd;
        double integral = 0.0;
        double previous_rate = 0.0;
    };

    std::array<Axis, 3> axes_;
    bool have_previous_rates_ = false;
};


#endif //CONTROLLER_CONTROLLER_H
