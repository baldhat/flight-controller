#include <stdio.h>
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "Controller.hpp"

extern "C" void app_main()
{
    Controller controller;

    while (true) {
        auto output = controller.update(State{}, 0.5);
        printf("Controller output: %ld, %ld, %ld, %ld\n", output.motor1, output.motor2, output.motor3, output.motor4);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}