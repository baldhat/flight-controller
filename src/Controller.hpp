//
// Created by baldhat on 10/4/26.
//

#ifndef CONTROLLER_CONTROLLER_H
#define CONTROLLER_CONTROLLER_H

#include "cstdint"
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
    Controller() = delete;
    Controller(float rp_kp, float rp_ki, float rp_kd, float yaw_kp,  float yaw_ki, float yaw_kd);

    void reset();

    Command update(
        const State& state,
        const Input &input,
        float dt
    );

private:
    float rp_kp_;
    float rp_ki_;
    float rp_kd_;
    float yaw_kp_;
    float yaw_ki_;
    float yaw_kd_;

    float pitch_integral_{0};
    float roll_integral_{0};
    float yaw_integral_{0};

    float previous_pitch_{0};
    float previous_roll_{0};
    float previous_yaw_{0};
};


#endif //CONTROLLER_CONTROLLER_H
