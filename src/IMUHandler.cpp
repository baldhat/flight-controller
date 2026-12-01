//
// Created by baldhat on 11/27/26.
//

#include "IMUHandler.h"

#include <esp_timer.h>

#include "helpers.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

IMUHandler::IMUHandler(gpio_num_t sclkPin, gpio_num_t mosiPin,
                       gpio_num_t misoPin, gpio_num_t csPin) {
    createBusAndDevice(sclkPin, mosiPin, misoPin, csPin);
    enableSPI();
    testChipId();
    softReset();
    enableSPI();
    enableFeatureEngine();
    setAxisMapping();
    configureFifo();
    configureModes();
    readErrors();
    vTaskDelay(pdMS_TO_TICKS(100)); // sensor stabilization
    flushFifo();
    calibrate();
    // fifo interrupt setup
}

IMUHandler::~IMUHandler() {
    printf("[IMUHandler]: Destructing IMUHandler...\n");
    ESP_ERROR_CHECK(spi_bus_remove_device(dev_handle));
    ESP_ERROR_CHECK(spi_bus_free(SPI2_HOST));
    printf("[IMUHandler]: Deleted SPI bus and device...\n");
}

void IMUHandler::createBusAndDevice(gpio_num_t sclkPin, gpio_num_t mosiPin,
                                    gpio_num_t misoPin, gpio_num_t csPin) {
    printf("[IMUHandler]: Initializing IMU device...\n");
    spi_bus_config_t bus_cfg = {};
    bus_cfg.sclk_io_num = sclkPin;
    bus_cfg.mosi_io_num = mosiPin;
    bus_cfg.miso_io_num = misoPin;
    bus_cfg.quadwp_io_num = -1;
    bus_cfg.quadhd_io_num = -1;
    bus_cfg.data4_io_num = -1;
    bus_cfg.data5_io_num = -1;
    bus_cfg.data6_io_num = -1;
    bus_cfg.data7_io_num = -1;

    ESP_ERROR_CHECK(spi_bus_initialize(
        SPI2_HOST, &bus_cfg, SPI_DMA_DISABLED
    ));

    spi_device_interface_config_t dev_cfg = {};
    dev_cfg.clock_speed_hz = 10'000'000;
    dev_cfg.mode = 0;
    dev_cfg.spics_io_num = csPin;
    dev_cfg.queue_size = 1;

    ESP_ERROR_CHECK(spi_bus_add_device(
        SPI2_HOST, &dev_cfg, &dev_handle
    ));
    printf("[IMUHandler]: Added bus device...\n");
}

std::uint16_t IMUHandler::readRegister(std::uint8_t reg) {
    std::uint8_t tx[4] = {
        static_cast<std::uint8_t>(reg | 0x80), 0, 0, 0
    };
    std::uint8_t rx[4] = {};

    spi_transaction_t t = {};
    t.length = sizeof(tx) * 8;
    t.tx_buffer = tx;
    t.rx_buffer = rx;

    ESP_ERROR_CHECK(spi_device_polling_transmit(dev_handle, &t));
    esp_rom_delay_us(2);

    return static_cast<std::uint16_t>(rx[2]) |
               (static_cast<std::uint16_t>(rx[3]) << 8);
}

void IMUHandler::writeRegister(std::uint8_t reg, std::uint16_t word, int delayUs) {
    std::uint8_t tx[3] = {
       static_cast<std::uint8_t>(reg & 0x7F),
        static_cast<std::uint8_t>(word & 0xFF),
        static_cast<std::uint8_t>(word >> 8)
    };

    spi_transaction_t t = {};
    t.length = sizeof(tx) * 8;
    t.tx_buffer = tx;

    ESP_ERROR_CHECK(spi_device_polling_transmit(dev_handle, &t));
    esp_rom_delay_us(delayUs);
}

void IMUHandler::testChipId() {
    auto raw_id = readRegister(chip_id_reg);
    uint8_t chip_id = raw_id & 0xFF;
    printf("[IMUHandler]: Chip ID: 0x%04X\n", chip_id);
    if (chip_id != 0x43) {
        printf("[IMUHandler]: Wrong Chip ID!!!\n");
    }
}

void IMUHandler::enableSPI() {
    (void)readRegister(chip_id_reg); // Dummy read to select SPI
    esp_rom_delay_us(250);
}


void IMUHandler::softReset() {
    writeRegister(command_reg, 0xDEAF);
    printf("[IMUHandler]: Soft reset triggered\n");
    vTaskDelay(pdMS_TO_TICKS(10));
}

void IMUHandler::enableFeatureEngine() {
    writeRegister(feature_io_2, 0x012C);
    writeRegister(feature_io_status, 0x0001);
    writeRegister(feature_ctrl, 0x0001);
    auto status = readRegister(feature_io_1) & 0b1111;
    while (status != 0b0001) {
        vTaskDelay(pdMS_TO_TICKS(10));
        status = readRegister(feature_io_1) & 0b1111;
    }
    printf("[IMUHandler]: Feature engine activated\n");
}

void IMUHandler::configureFifo() {
    auto fifoConf = readRegister(fifo_conf_reg);
    // don't stop on full
    fifoConf = helpers::setBits(fifoConf, 0b0, 0, 1);
    // enable sensor time
    fifoConf = helpers::setBits(fifoConf, 0b1, 8, 1);
    // enable accelerometer
    fifoConf = helpers::setBits(fifoConf, 0b1, 9, 1);
    // enable gyroscope
    fifoConf = helpers::setBits(fifoConf, 0b1, 10, 1);
    // disable temperature
    fifoConf = helpers::setBits(fifoConf, 0b0, 11, 1);
    writeRegister(fifo_conf_reg, fifoConf);

    auto writtenConf = readRegister(fifo_conf_reg);
    if (writtenConf != fifoConf) {
        printf("[IMUHandler]: Failed writing FIFO configuration!\n");
    }
}

void IMUHandler::readErrors() {
    auto data = readRegister(err_reg);
    bool fatalError = data >> 0 & 0x01;
    if (fatalError) {
        printf("[IMUHandler]: Fatal Error!!!\n");
    }
    bool feature_engine_overload = data >> 2 & 0x01;
    if (feature_engine_overload) {
        printf("[IMUHandler]: Feature Engine Overloaded!!!\n");
    }
    bool feature_engine_watchdog = data >> 4 & 0x01;
    if (feature_engine_watchdog) {
        printf("[IMUHandler]: Feature Engine Watchdog triggered!!!\n");
    }
    bool acc_conf_error = data >> 5 & 0x01;
    printf("[IMUHandler]: Accelerometer configuration %s!!!\n", acc_conf_error ? "failed" : "success");
    bool gyr_conf_error = data >> 6 & 0x01;
    printf("[IMUHandler]: Gyroscope configuration %s!!!\n", gyr_conf_error ? "failed" : "success");

    bool i3c_error_0 = data >> 8 & 0x01;
    if (i3c_error_0) {
        printf("[IMUHandler]: i3c_error_0 error!!!\n");
    }
    bool i3c_error_3 = data >> 11 & 0x01;
    if (i3c_error_3) {
        printf("[IMUHandler]: i3c_error_3 error!!!\n");
    }
}

void IMUHandler::waitDataTxReady() {
    while ((readRegister(feature_data_status) & (1u << 1)) == 0) {
        vTaskDelay(pdMS_TO_TICKS(10));
        printf("[IMUHandler]: Waiting for feature engines data tx to become ready...");
    }
}

void IMUHandler::writeExtendedRegister(std::uint8_t reg, std::vector<std::uint16_t> words) {
    waitDataTxReady();
    writeRegister(feature_data_addr, reg);
    for (const auto& word : words) {
        writeRegister(feature_data_tx, word);
    }
}

std::vector<std::uint16_t> IMUHandler::readExtendedRegister(std::uint8_t reg, int numRead) {
    waitDataTxReady();
    writeRegister(feature_data_addr, reg);
    std::vector<std::uint16_t> words;
    for (int i = 0; i < numRead; i++) {
        auto word = readRegister(feature_data_tx);
        words.push_back(word);
    }

    return words;
}

void IMUHandler::setAxisMapping() {
    printf("[IMUHandler]: Setting axis mapping...\n");

    auto axisMappings = readExtendedRegister(axis_mapping_reg, 1);
    if (axisMappings.size() != 1) {
        printf("[IMUHandler]: Axis Mappings not found!!!\n");
        return;
    }
    auto axisMapping = axisMappings[0];
    // Default mapping, x=x, y=y, z=z
    axisMapping = helpers::setBits(axisMapping, 0b000, 0, 3);
    // Default x
    axisMapping = helpers::setBits(axisMapping, 0b1, 3, 1);
    // Inverted y
    axisMapping = helpers::setBits(axisMapping, 0b0, 4, 1);
    // Inverted z
    axisMapping = helpers::setBits(axisMapping, 0b1, 5, 1);
    writeExtendedRegister(axis_mapping_reg, {axisMapping});
    writeRegister(command_reg, 0x0300);

    auto io1Reg = readRegister(feature_io_1);
    auto axisMapComplete = (io1Reg >> 10) & 0b1;
    auto error = io1Reg & 0b1111;
    while (axisMapComplete == 0 && error != 0x6) {
        esp_rom_delay_us(100);

        io1Reg = readRegister(feature_io_1);
        axisMapComplete = (io1Reg >> 10) & 1;
        error = io1Reg & 0x0F;
    }
    if (error == 0b0110) {
        printf("[IMUHandler]: Failed to apply axis map command!!!\n");
    } else if (error != 0b0101) {
        printf("[IMUHandler]: Unknown error when applying axis mapping!\n");
    } else {
        printf("[IMUHandler]: Applied axis map command!!!\n");
    }
}

void IMUHandler::configureModes() {
    auto accConf = readRegister(acc_conf_reg);

    // 0b1100 = 1.6 kHz
    accConf = helpers::setBits(accConf, 0b1100, 0, 4);
    // 0b010 = +/- 8g
    accConf = helpers::setBits(accConf, 0b010, 4, 3);
    // 0b111 = high performance mode
    accConf = helpers::setBits(accConf, 0b111, 12, 3);

    writeRegister(acc_conf_reg, accConf);
    auto confirmedAccConf = readRegister(acc_conf_reg);
    if (confirmedAccConf != accConf) {
        printf("[IMUHandler]: Failed to set accelerometer configuration");
    }

    auto gyroConf = readRegister(gyr_conf_reg);
    // 0b1100 = 1.6 kHz
    gyroConf = helpers::setBits(gyroConf, 0b1100, 0, 4);
    // 0b010 = +/- 500°/s
    gyroConf = helpers::setBits(gyroConf, 0b010, 4, 3);
    // 0b1 = gyr_odr/4
    gyroConf = helpers::setBits(gyroConf, 0b1, 7, 1);
    // 0b111 = high performance mode
    gyroConf = helpers::setBits(gyroConf, 0b111, 12, 3);

    writeRegister(gyr_conf_reg, gyroConf);
    auto confirmedGyroConf = readRegister(gyr_conf_reg);
    if (confirmedGyroConf != gyroConf) {
        printf("[IMUHandler]: Failed to set gyroscope configuration");
    }
}

void IMUHandler::flushFifo() {
    auto fifoCtrl = readRegister(fifo_ctrl_reg);
    fifoCtrl = helpers::setBits(fifoCtrl, 0b1, 0, 1);
    writeRegister(fifo_ctrl_reg, fifoCtrl);
}

void IMUHandler::calibrate() {
    constexpr int64_t calibrationDurationUs = 1'000'000;

    int64_t accSumX = 0, accSumY = 0, accSumZ = 0;
    int64_t gyrSumX = 0, gyrSumY = 0, gyrSumZ = 0;
    size_t sampleCount = 0;

    const int64_t startTime = esp_timer_get_time();

    while (esp_timer_get_time() - startTime < calibrationDurationUs) {
        const auto frames = readFrames();

        for (const auto& frame : frames) {
            accSumX += frame.acc_x_f;
            accSumY += frame.acc_y_r;
            accSumZ += frame.acc_z_d;

            gyrSumX += frame.gyr_x_f;
            gyrSumY += frame.gyr_y_r;
            gyrSumZ += frame.gyr_z_d;

            ++sampleCount;
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }

    if (sampleCount == 0) {
        printf("[IMUHandler]: Calibration failed: no samples\n");
        return;
    }

    const float invN = 1.0f / sampleCount;

    // Gyroscope biases (expected angular velocity = 0)
    gyroBiasX = gyrSumX * invN;
    gyroBiasY = gyrSumY * invN;
    gyroBiasZ = gyrSumZ * invN;

    // Accelerometer biases (level drone, Z pointing down)
    accBiasX = accSumX * invN;
    accBiasY = accSumY * invN;
    accBiasZ = accSumZ * invN + lsb_per_g;

    printf("[IMUHandler]: Calibration completed using %zu samples\n",
           sampleCount);
    printf("IMUHandler]: accBiasX/Y/Z: %f/%f/%f\n", accBiasX, accBiasY, accBiasZ);
    printf("IMUHandler]: gyroBiasX/Y/Z: %f/%f/%f\n", gyroBiasX, gyroBiasY, gyroBiasZ);
}

std::vector<FIFOFrame> IMUHandler::readFrames() {
    constexpr size_t maxBurstFrames = 4;

    size_t remaining = (readRegister(fifo_fill_level_reg) & 0x07FF) / 7;

    std::vector<FIFOFrame> result;
    result.reserve(remaining);

    while (remaining > 0) {
        size_t count = std::min(remaining, maxBurstFrames);

        uint8_t tx[2 + 4 * frameBytes] = {0x96};
        uint8_t rx[2 + 4 * frameBytes] = {};

        spi_transaction_t t = {};
        t.length = (2 + count * frameBytes) * 8;
        t.tx_buffer = tx;
        t.rx_buffer = rx;

        ESP_ERROR_CHECK(spi_device_polling_transmit(dev_handle, &t));

        // First two bytes: register address phase and SPI dummy byte.
        auto word = [&](size_t offset) -> uint16_t {
            return static_cast<uint16_t>(rx[offset]) |
                   (static_cast<uint16_t>(rx[offset + 1]) << 8);
        };

        for (size_t i = 0; i < count; ++i) {
            size_t p = 2 + i * frameBytes;

            // Skip invalid frames
            if (word(p) == 0x7F01 || word(p + 6) == 0x7F02)
                continue;

            result.push_back({
                static_cast<int16_t>(word(p)),
                static_cast<int16_t>(word(p + 2)),
                static_cast<int16_t>(word(p + 4)),
                static_cast<int16_t>(word(p + 6)),
                static_cast<int16_t>(word(p + 8)),
                static_cast<int16_t>(word(p + 10)),
                word(p + 12)
            });
        }

        remaining -= count;
    }

    return result;

}

IMUState IMUHandler::read() {
    IMUState aggregatedState{};

    auto frames = readFrames();

    if (frames.empty()) {
        return aggregatedState;
    }

    auto invNumFrames = 1.0 / frames.size();

    for (const auto& frame : frames) {
        aggregatedState.acc_x_f += (static_cast<float>(frame.acc_x_f) - accBiasX) / lsb_per_g * g;
        aggregatedState.acc_y_r += (static_cast<float>(frame.acc_y_r) - accBiasY) / lsb_per_g * g;
        aggregatedState.acc_z_d += (static_cast<float>(frame.acc_z_d) - accBiasZ) / lsb_per_g * g;
        aggregatedState.omega_x_f += (static_cast<float>(frame.gyr_x_f)  - gyroBiasX) / lsb_per_degree * degToRad;
        aggregatedState.omega_y_r += (static_cast<float>(frame.gyr_y_r)  - gyroBiasY) / lsb_per_degree * degToRad;
        aggregatedState.omega_z_d += (static_cast<float>(frame.gyr_z_d)  - gyroBiasZ) / lsb_per_degree * degToRad;
        aggregatedState.micros += 1000000.0 / 1600.0; // micros per frame at 1.6 kHz
    }


    aggregatedState.acc_x_f *= invNumFrames;
    aggregatedState.acc_y_r *= invNumFrames;
    aggregatedState.acc_z_d *= invNumFrames;
    aggregatedState.omega_x_f *= invNumFrames;
    aggregatedState.omega_y_r *= invNumFrames;
    aggregatedState.omega_z_d *= invNumFrames;
    return aggregatedState;
}


