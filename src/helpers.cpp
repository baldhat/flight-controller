//
// Created by baldhat on 11/27/26.
//

#include "helpers.h"

namespace helpers {
    std::uint16_t setBits(std::uint16_t word, std::uint16_t value,
                 unsigned shift, unsigned width) {
        std::uint16_t mask = static_cast<std::uint16_t>(
            ((1u << width) - 1u) << shift
        );

        return (word & ~mask) | ((value << shift) & mask);
    }
}
