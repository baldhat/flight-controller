//
// Created by baldhat on 10/4/26.
//

#ifndef CONTROLLER_CONTROLLER_H
#define CONTROLLER_CONTROLLER_H

#include "cstdint"

struct State {
    float x;
    float y;
    float z;
};

struct Command {
    std::int32_t motor1;
    std::int32_t motor2;
    std::int32_t motor3;
    std::int32_t motor4;
};

class Controller {
public:
    Controller() = default;

    void reset();

    Command update(
        const State& state,
        float dt
    );

};


#endif //CONTROLLER_CONTROLLER_H
