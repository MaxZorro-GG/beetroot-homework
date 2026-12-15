#include <cstdio>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "spi_drv.hpp"
#include "bme280.hpp"

namespace {
// Тактова частота SPI, Гц (1 МГц).
constexpr int kClockHz = 1000000;
// SPI-режим 0: CPOL = 0, CPHA = 0.
constexpr int kSpiMode = 0;
// Порядок бітів: false — MSB first.
constexpr bool kSpiLsbFirst = false;
// Максимальний розмір однієї транзакції, байтів.
constexpr int kFrameBytes = static_cast<int>(bme280::kMaxFrameBytes);
// Пауза після ініціалізації SPI перед першим зверненням до датчика.
constexpr uint32_t kStartupDelayMs = 100;
// Період опитування датчика.
constexpr uint32_t kPollPeriodMs = 1000;
// Пауза перед повторною спробою після помилки датчика.
constexpr uint32_t kRetryDelayMs = 1000;
} // namespace

extern "C" void app_main()
{
    std::puts("Application started: BMP280 / BME280 SPI");
    std::fflush(stdout);
    spi_device_handle_t sensor = nullptr;
    if (!spi_drv::init_spi(sensor, kClockHz, kSpiMode, kSpiLsbFirst, kFrameBytes)) {
        std::puts("SPI initialization FAILED");
        return;
    }
    std::puts("SPI initialization OK");
    vTaskDelay(pdMS_TO_TICKS(kStartupDelayMs) + 1);

    while (true) {
        bme280::BmeCalibration calibration{};
        esp_err_t err = bme280::configure_bme280(sensor, calibration);
        if (err != ESP_OK) {
            std::printf("Sensor init: %s\n", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(kRetryDelayMs));
            continue;
        }
        std::puts(calibration.chip_id == bme280::kBme280Id ? "BME280" : "BMP280");

        while (true) {
            bme280::BmeReading reading{};
            err = bme280::read_bme280(sensor, calibration, reading);
            if (err != ESP_OK) {
                std::printf("Sensor read: %s\n", esp_err_to_name(err));
                vTaskDelay(pdMS_TO_TICKS(kRetryDelayMs));
                break; // Повторна конфігурація датчика.
            }
            std::printf("T = %.2f C | P = %.2f hPa",
                        reading.temperature_c, reading.pressure_hpa);
            if (calibration.chip_id == bme280::kBme280Id) {
                std::printf(" | H = %.2f %%RH", reading.humidity_pct);
            }
            std::puts("");
            std::fflush(stdout);
            vTaskDelay(pdMS_TO_TICKS(kPollPeriodMs));
        }
    }
}
