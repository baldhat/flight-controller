#include "AttitudeController.hpp"
#include "Controller.hpp"
#include "DShotSender.hpp"
#include "IMUHandler.h"
#include "MavlinkConnector.hpp"

#include "esp_timer.h"
#include "freertos/task.h"
#include "sdkconfig.h"

namespace {
constexpr std::int64_t esc_startup_us = 5'000'000;
constexpr std::int64_t imu_timeout_us = 50'000;
constexpr std::uint64_t control_period_us = 2'000;

void notify_control_loop(void* task) {
    xTaskNotifyGive(static_cast<TaskHandle_t>(task));
}

double dshot_throttle(std::int32_t pwm) {
    return static_cast<double>(pwm - Controller::minimum_pwm)
        / (Controller::maximum_pwm - Controller::minimum_pwm);
}
}

extern "C" void app_main() {
    auto& sender = DShotSender::start();
    const auto arm_after_us = esp_timer_get_time() + esc_startup_us;
    IMUHandler imu(GPIO_NUM_6, GPIO_NUM_7, GPIO_NUM_14, GPIO_NUM_20);
#ifdef CONFIG_ESP_CONSOLE_UART
    MavlinkConnector mavlink(static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM));
#else
    MavlinkConnector mavlink(UART_NUM_0);
#endif

    AttitudeEstimator estimator;
    const AttitudeController attitude_controller(4.0f, 2.0f, 3.0f, 2.0f);
    // Initial gains in PWM units, to be tuned on the airframe.
    Controller rate_controller(40.0f, 25.0f, 0.3f, 30.0f, 15.0f, 0.0f);

    const esp_timer_create_args_t timer_config{
        .callback = notify_control_loop,
        .arg = xTaskGetCurrentTaskHandle(),
        .dispatch_method = ESP_TIMER_TASK,
        .name = "flight_control",
        .skip_unhandled_events = true,
    };
    esp_timer_handle_t control_timer = nullptr;
    ESP_ERROR_CHECK(esp_timer_create(&timer_config, &control_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(control_timer, control_period_us));

    std::int64_t last_imu_us = 0;
    std::uint32_t arm_count = 0;
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const IMUState sample = imu.read();
        const auto now_us = esp_timer_get_time();

        if (estimator.attitude() && now_us - last_imu_us >= imu_timeout_us) {
            estimator.reset();
            mavlink.disarm();
            rate_controller.reset();
            sender.set_throttles({});
        }

        const float dt = static_cast<float>(sample.micros) * 1e-6f;
        const State rates{sample.omega_x_f, sample.omega_y_r, sample.omega_z_d};
        const bool fresh_imu = sample.micros > 0
            && estimator.update(rates, sample.acc_x_f, sample.acc_y_r, sample.acc_z_d, dt);
        if (fresh_imu) {
            last_imu_us = now_us;
        }

        mavlink.poll(now_us, estimator.attitude().has_value() && now_us >= arm_after_us);
        if (const auto calibration = mavlink.pendingCalibration()) {
            sender.set_throttles({});
            estimator.reset();
            rate_controller.reset();
            const bool success = imu.calibrate(*calibration == MavlinkConnector::Calibration::LevelImu);
            mavlink.finishCalibration(success, esp_timer_get_time());
            continue;
        }
        mavlink.publishImu(sample, now_us);
        if (fresh_imu) {
            mavlink.publishAttitude(*estimator.attitude(), rates, now_us);
        }

        if (arm_count != mavlink.armCount()) {
            arm_count = mavlink.armCount();
            rate_controller.reset();
        }

        const auto* setpoint = mavlink.activeSetpoint();
        if (!setpoint || setpoint->thrust == 0.0f) {
            rate_controller.reset();
            sender.set_throttles({});
            continue;
        }
        if (!fresh_imu) {
            continue;
        }

        const Input input = attitude_controller.update(*estimator.attitude(), *setpoint);
        const auto command = rate_controller.tryUpdate(rates, input, dt);
        if (!command) {
            mavlink.disarm();
            rate_controller.reset();
            sender.set_throttles({});
            continue;
        }

        sender.set_throttles({
            dshot_throttle(command->motor1_pwm),
            dshot_throttle(command->motor2_pwm),
            dshot_throttle(command->motor3_pwm),
            dshot_throttle(command->motor4_pwm),
        });
    }
}
