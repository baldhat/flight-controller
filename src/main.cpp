#include <esp_timer.h>

#include "DShotSender.hpp"
#include "IMUHandler.h"
#include <cmath>
#include <algorithm>


#include "freertos/task.h"

namespace {
    constexpr uint32_t arming_interval_ms = 5000;
    constexpr uint32_t test_interval_ms = 3000;
    constexpr double test_throttle = 0.101;
}

extern "C" void app_main()
{
    vTaskDelay(pdMS_TO_TICKS(test_interval_ms));

    IMUHandler imu(GPIO_NUM_6, GPIO_NUM_7, GPIO_NUM_14, GPIO_NUM_20);
    // Initial orientation: no rotation
    float qw = 1.0f;
    float qx = 0.0f;
    float qy = 0.0f;
    float qz = 0.0f;

    constexpr float radToDeg = 180.0f / 3.14159265358979323846f;

    int64_t lastPrint = esp_timer_get_time();

    while (true) {
        const IMUState state = imu.read();

        // Duration covered by the FIFO samples, in seconds
        const float dt = static_cast<float>(state.micros) * 1e-6f;

        if (dt > 0.0f) {
            // Angular velocities in rad/s
            const float wx = state.omega_x_f;
            const float wy = state.omega_y_r;
            const float wz = state.omega_z_d;

            // Integrate quaternion using angular velocity
            const float halfDt = 0.5f * dt;

            const float dw = (-qx * wx - qy * wy - qz * wz) * halfDt;
            const float dx = ( qw * wx + qy * wz - qz * wy) * halfDt;
            const float dy = ( qw * wy - qx * wz + qz * wx) * halfDt;
            const float dz = ( qw * wz + qx * wy - qy * wx) * halfDt;

            qw += dw;
            qx += dx;
            qy += dy;
            qz += dz;

            // Normalize quaternion
            const float norm = std::sqrt(
                qw * qw + qx * qx + qy * qy + qz * qz
            );

            qw /= norm;
            qx /= norm;
            qy /= norm;
            qz /= norm;
        }

        const int64_t now = esp_timer_get_time();

        if (now - lastPrint >= 300'000) {
            lastPrint = now;

            // Quaternion to Euler angles
            const float roll = std::atan2(
                2.0f * (qw * qx + qy * qz),
                1.0f - 2.0f * (qx * qx + qy * qy)
            );

            const float pitch = std::asin(std::clamp(
                2.0f * (qw * qy - qz * qx),
                -1.0f, 1.0f
            ));

            const float yaw = std::atan2(
                2.0f * (qw * qz + qx * qy),
                1.0f - 2.0f * (qy * qy + qz * qz)
            );

            printf("Roll: %7.2f° | Pitch: %7.2f° | Yaw: %7.2f°\n",
                   roll * radToDeg,
                   pitch * radToDeg,
                   yaw * radToDeg);
        }

        vTaskDelay(1);
    }
}
