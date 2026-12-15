#pragma once

#include "spi_drv.hpp"

namespace bme280 {

constexpr uint8_t kBmp280Id = 0x58;
constexpr uint8_t kBme280Id = 0x60;
// 1 керувальний байт + до 26 байтів калібрування.
constexpr std::size_t kMaxFrameBytes = 27;

struct BmeCalibration {
    uint16_t t1;
    int16_t t2, t3;
    uint16_t p1;
    int16_t p2, p3, p4, p5, p6, p7, p8, p9;
    uint8_t h1;
    int16_t h2;
    uint8_t h3;
    int16_t h4, h5;
    int8_t h6;
    uint8_t chip_id; // 0x58 — BMP280, 0x60 — BME280.
};

struct BmeReading {
    double temperature_c;
    double pressure_hpa;
    double humidity_pct;
};

// Читання ID, конфігурація та читання вимірювань.
esp_err_t read_chip_id(spi_device_handle_t sensor, uint8_t& id);
esp_err_t configure_bme280(spi_device_handle_t sensor, BmeCalibration& calibration);
esp_err_t read_bme280(spi_device_handle_t sensor, const BmeCalibration& c,
                      BmeReading& reading);

} // namespace bme280
