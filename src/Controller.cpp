//
// Created by baldhat on 10/4/26.
//

#include "Controller.hpp"

void Controller::reset() {

}

Command Controller::update(const State &state,
                           float dt) {
    return Command{2000, 2000, 2000, 2000};
}