//
// Created by baldhat on 11/27/26.
//

#ifndef CONTROLLER_IMUHANDLER_H
#define CONTROLLER_IMUHANDLER_H

#include <cstdint>
#include <vector>

#include "driver/spi_master.h"
#include "driver/gpio.h"

struct IMUState {
    float omega_x_f{0.0};
    float omega_y_r{0.0};
    float omega_z_d{0.0};
    float acc_x_f{0.0};
    float acc_y_r{0.0};
    float acc_z_d{0.0};
    long micros{0};
};

struct FIFOFrame {
    std::int16_t acc_x_f{0};
    std::int16_t acc_y_r{0};
    std::int16_t acc_z_d{0};
    std::int16_t gyr_x_f{0};
    std::int16_t gyr_y_r{0};
    std::int16_t gyr_z_d{0};
    std::uint16_t time{0};
};
static constexpr int frameSize{7};
static constexpr int frameBytes{frameSize * 2};

// At +/- 500°/s
static constexpr double g{9.80665};
static constexpr double lsb_per_degree{65.536};
// At +/- 8g
static constexpr double degToRad{0.01745329252};
static constexpr double lsb_per_g{4096.0};

class IMUHandler {
public:
    IMUHandler(gpio_num_t sclkPin, gpio_num_t mosiPin,
               gpio_num_t misoPin, gpio_num_t csPin);
    ~IMUHandler();

    IMUState read();
    bool calibrate(bool level_imu = true);

private:
    spi_device_handle_t dev_handle{};
    IMUState state{};

    float accBiasX{0.0};
    float accBiasY{0.0};
    float accBiasZ{0.0};
    float gyroBiasX{0.0};
    float gyroBiasY{0.0};
    float gyroBiasZ{0.0};

    // registers
    std::uint8_t chip_id_reg{0x00};
    std::uint8_t err_reg{0x01};
    
    std::uint8_t acc_x_reg{0x03};
    std::uint8_t acc_y_reg{0x04};
    std::uint8_t acc_z_reg{0x05};
    std::uint8_t gyr_x_reg{0x06};
    std::uint8_t gyr_y_reg{0x07};
    std::uint8_t gyr_z_reg{0x08};

    std::uint8_t feature_io_0{0x10};
    std::uint8_t feature_io_1{0x11};
    std::uint8_t feature_io_2{0x12};
    std::uint8_t feature_io_3{0x13};
    std::uint8_t fifo_fill_level_reg{0x15};
    std::uint8_t feature_io_status{0x18};

    std::uint8_t acc_conf_reg{0x20};
    std::uint8_t gyr_conf_reg{0x21};

    std::uint8_t fifo_conf_reg{0x36};
    std::uint8_t fifo_ctrl_reg{0x37};

    std::uint8_t feature_ctrl{0x40};
    std::uint8_t feature_data_addr{0x41};
    std::uint8_t feature_data_tx{0x42};
    std::uint8_t feature_data_status{0x43};
    std::uint8_t feature_engine_status{0x45};

    std::uint8_t command_reg{0x7E};

    // extended registers
    std::uint8_t axis_mapping_reg{0x03};

    void createBusAndDevice(gpio_num_t sclkPin, gpio_num_t mosiPin,
                            gpio_num_t misoPin, gpio_num_t csPin);

    std::uint16_t readRegister(std::uint8_t reg);
    void writeRegister(std::uint8_t reg, std::uint16_t word, int delayUs = 460);

    void waitDataTxReady();
    void writeExtendedRegister(std::uint8_t reg, std::vector<std::uint16_t> words);
    std::vector<std::uint16_t> readExtendedRegister(std::uint8_t reg, int numRead);

    void enableSPI();
    void testChipId();
    void configureFifo();
    void enableFeatureEngine();
    void softReset();
    void readErrors();
    void setAxisMapping();
    void configureModes();
    void flushFifo();

    std::vector<FIFOFrame> readFrames();
};


#endif //CONTROLLER_IMUHANDLER_H
