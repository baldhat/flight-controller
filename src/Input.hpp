//
// Created by baldhat on 10/6/26.
//

#ifndef CONTROLLER_INPUTS_H
#define CONTROLLER_INPUTS_H


struct Input {
    Input(const float aYaw, const float aThrottle, const float aRoll, const float aPitch);
    float yaw{0.0};
    float throttle{1000.0};
    float roll{0.0};
    float pitch{0.0};

};


#endif //CONTROLLER_INPUTS_H
