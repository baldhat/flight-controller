//
// Created by baldhat on 11/27/26.
//

#ifndef CONTROLLER_HELPERS_H
#define CONTROLLER_HELPERS_H

#include <cstdint>

namespace helpers {
    uint16_t setBits(uint16_t word, uint16_t value,
                 unsigned shift, unsigned width);
}

#endif //CONTROLLER_HELPERS_H
