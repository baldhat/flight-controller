#pragma once

#include <array>
#include <stddef.h>
#include <stdint.h>

#include "driver/parlio_tx.h"
#include "freertos/FreeRTOS.h"

class DShotSender {
public:
    static constexpr size_t motor_count = 4;
    using Throttles = std::array<double, motor_count>;

    static DShotSender& start();

    // Values in [0, 1] follow GPIO order 2, 3, 18, 19. Zero or an invalid value stops its motor.
    // Refresh active throttles within 50 ms to keep them running.
    void set_throttles(const Throttles& throttles);

private:
    DShotSender();
    ~DShotSender() = default;
    DShotSender(const DShotSender&) = delete;
    DShotSender& operator=(const DShotSender&) = delete;

    static void send_task(void* context);
    void send_frames();

    parlio_tx_unit_handle_t tx_unit_ = nullptr;
    portMUX_TYPE frames_lock_ = portMUX_INITIALIZER_UNLOCKED;
    std::array<uint16_t, motor_count> frames_{};
    int64_t last_update_us_ = 0;
};
