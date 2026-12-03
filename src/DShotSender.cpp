#include "DShotSender.hpp"

#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "freertos/task.h"

namespace {
constexpr size_t motor_count = DShotSender::motor_count;
constexpr std::array<gpio_num_t, motor_count> pins = {GPIO_NUM_2, GPIO_NUM_3, GPIO_NUM_18, GPIO_NUM_19};
static_assert(motor_count == 4, "DShot packing uses a four-bit PARLIO bus");

constexpr uint16_t min_throttle = 48;
constexpr uint16_t max_throttle = 2047;
constexpr uint16_t motor_stop_frame = 0;
constexpr uint8_t frame_bit_count = 16;
constexpr uint32_t frame_interval_us = 1000;
constexpr TickType_t keepalive_wait_ticks = pdMS_TO_TICKS(20);
constexpr int transmit_timeout_ms = 20;
constexpr int64_t throttle_timeout_us = 50'000;
constexpr uint32_t minimum_idle_us = 50;
constexpr uint32_t samples_per_bit = 8;
constexpr uint32_t sample_rate_hz = 300000 * samples_per_bit;
constexpr size_t frame_bytes = frame_bit_count * samples_per_bit / 2;
constexpr size_t idle_bytes = sample_rate_hz * minimum_idle_us / 1000000 / 2;
constexpr size_t dma_alignment = 32;
constexpr size_t waveform_bytes = (frame_bytes + idle_bytes + dma_alignment - 1)
    / dma_alignment * dma_alignment;
using DShotWaveform = uint8_t[waveform_bytes];
using DShotFrames = std::array<uint16_t, motor_count>;

uint16_t make_dshot_frame(double throttle)
{
    if (!(throttle > 0.0 && throttle <= 1.0))
        return motor_stop_frame;

    const auto value = min_throttle + static_cast<uint16_t>(throttle * (max_throttle - min_throttle) + 0.5);
    const uint16_t payload = value << 1; // Leave the telemetry request bit clear.
    const uint8_t checksum = (payload ^ (payload >> 4) ^ (payload >> 8)) & 0x0F;
    return (payload << 4) | checksum;
}

constexpr uint8_t pack_samples(uint8_t first, uint8_t second)
{
    return (first << motor_count) | second;
}

void encode_dshot_waveform(DShotWaveform& waveform, const DShotFrames& frames)
{
    constexpr uint8_t all_high = (1U << motor_count) - 1;
    auto* next_byte = waveform;
    for (uint16_t bit_mask = 0x8000; bit_mask != 0; bit_mask >>= 1) {
        uint8_t long_pulse_lanes = 0;
        for (size_t lane = 0; lane < motor_count; ++lane) {
            if (frames[lane] & bit_mask)
                long_pulse_lanes |= 1U << lane;
        }

        // Each byte holds two samples. Each nibble has one bit per motor.
        // All lanes go high for 3 samples. Ones stay high for 3 more samples.
        *next_byte++ = pack_samples(all_high, all_high);
        *next_byte++ = pack_samples(all_high, long_pulse_lanes);
        *next_byte++ = pack_samples(long_pulse_lanes, long_pulse_lanes);
        *next_byte++ = 0;
    }
}

void notify_dshot_sender(void* context)
{
    xTaskNotifyGive(static_cast<TaskHandle_t>(context));
}
}

DShotSender& DShotSender::start()
{
    static DShotSender sender;
    return sender;
}

void DShotSender::set_throttles(const Throttles& throttles)
{
    DShotFrames frames;
    for (size_t lane = 0; lane < motor_count; ++lane)
        frames[lane] = make_dshot_frame(throttles[lane]);

    const int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&frames_lock_);
    frames_ = frames;
    last_update_us_ = now_us;
    portEXIT_CRITICAL(&frames_lock_);
}

void DShotSender::send_task(void* context)
{
    static_cast<DShotSender*>(context)->send_frames();
}

void DShotSender::send_frames()
{
    const parlio_transmit_config_t config = {};
    // The encoder rewrites the frame bytes and leaves the zero-filled idle tail intact.
    alignas(dma_alignment) static DRAM_ATTR DShotWaveform waveform{};

    while (true) {
        // Send even if the periodic timer notification is delayed.
        ulTaskNotifyTake(pdTRUE, keepalive_wait_ticks);

        portENTER_CRITICAL(&frames_lock_);
        DShotFrames frames = frames_;
        const int64_t last_update_us = last_update_us_;
        portEXIT_CRITICAL(&frames_lock_);

        if (esp_timer_get_time() - last_update_us >= throttle_timeout_us)
            frames.fill(motor_stop_frame);

        encode_dshot_waveform(waveform, frames);
        ESP_ERROR_CHECK(parlio_tx_unit_transmit(tx_unit_, waveform, sizeof(waveform) * 8, &config));
        // DMA owns the waveform until transmission completes.
        const auto result = parlio_tx_unit_wait_all_done(tx_unit_, transmit_timeout_ms);
        if (result == ESP_ERR_TIMEOUT) {
            // Cancel and recycle the stalled transfer before reusing its buffer.
            ESP_ERROR_CHECK(parlio_tx_unit_disable(tx_unit_));
            ESP_ERROR_CHECK(parlio_tx_unit_wait_all_done(tx_unit_, 0));
            ESP_ERROR_CHECK(parlio_tx_unit_enable(tx_unit_));
        } else {
            ESP_ERROR_CHECK(result);
        }
    }
}

DShotSender::DShotSender()
{
    gpio_config_t gpio_config_data = {};
    gpio_config_data.mode = GPIO_MODE_OUTPUT;
    for (const auto pin : pins) {
        gpio_config_data.pin_bit_mask |= 1ULL << pin;
        ESP_ERROR_CHECK(gpio_set_level(pin, 0));
    }
    ESP_ERROR_CHECK(gpio_config(&gpio_config_data));

    parlio_tx_unit_config_t tx_config = {};
    tx_config.clk_src = PARLIO_CLK_SRC_PLL_F240M;
    tx_config.clk_in_gpio_num = GPIO_NUM_NC;
    tx_config.clk_out_gpio_num = GPIO_NUM_NC;
    tx_config.valid_gpio_num = GPIO_NUM_NC;
    tx_config.output_clk_freq_hz = sample_rate_hz;
    tx_config.data_width = motor_count;
    tx_config.trans_queue_depth = 1;
    tx_config.max_transfer_size = waveform_bytes;
    tx_config.shift_edge = PARLIO_SHIFT_EDGE_POS;
    tx_config.bit_pack_order = PARLIO_BIT_PACK_ORDER_MSB;
    for (size_t lane = 0; lane < motor_count; ++lane)
        tx_config.data_gpio_nums[lane] = pins[lane];

    ESP_ERROR_CHECK(parlio_new_tx_unit(&tx_config, &tx_unit_));
    ESP_ERROR_CHECK(parlio_tx_unit_enable(tx_unit_));

    TaskHandle_t task = nullptr;
    const BaseType_t task_created = xTaskCreate(send_task, "dshot_tx", 3072, this, 5, &task);
    ESP_ERROR_CHECK(task_created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    esp_timer_create_args_t timer_config = {};
    timer_config.callback = notify_dshot_sender;
    timer_config.arg = task;
    timer_config.dispatch_method = ESP_TIMER_TASK;
    timer_config.name = "dshot";
    timer_config.skip_unhandled_events = true;

    esp_timer_handle_t timer = nullptr;
    ESP_ERROR_CHECK(esp_timer_create(&timer_config, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, frame_interval_us));
}
