#include <cstdio>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "spi_drv.hpp"
#include "bme280.hpp"
#include "ssd1306.hpp"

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

// --- Розмітка OLED ---
// Сторінки рядків на екрані (одна сторінка — 8 пікселів по висоті).
constexpr uint8_t kLineTitlePage = 0;
constexpr uint8_t kLineTempPage = 2;
constexpr uint8_t kLinePressPage = 4;
constexpr uint8_t kLineHumPage = 6;
// Початковий стовпець тексту.
constexpr uint8_t kTextColumn = 0;
// Розмір буфера для одного рядка тексту (21 символ на рядок + завершальний нуль).
constexpr std::size_t kLineBufferBytes = 22;
} // namespace

// Виводить покази BME280 на OLED (якщо дисплей ініціалізовано).
static void show_on_oled(const bme280::BmeReading& reading, bool has_humidity)
{
    if (!ssd1306::is_ready()) return;
    char line[kLineBufferBytes]{};
    ssd1306::clear();
    ssd1306::draw_text(kTextColumn, kLineTitlePage, "BME280 SPI");
    std::snprintf(line, sizeof(line), "T: %.2f C", reading.temperature_c);
    ssd1306::draw_text(kTextColumn, kLineTempPage, line);
    std::snprintf(line, sizeof(line), "P: %.2f hPa", reading.pressure_hpa);
    ssd1306::draw_text(kTextColumn, kLinePressPage, line);
    if (has_humidity) {
        std::snprintf(line, sizeof(line), "H: %.2f %%", reading.humidity_pct);
    } else {
        std::snprintf(line, sizeof(line), "H: --");
    }
    ssd1306::draw_text(kTextColumn, kLineHumPage, line);
    const esp_err_t err = ssd1306::flush();
    if (err != ESP_OK) {
        std::printf("OLED flush: %s\n", esp_err_to_name(err));
    }
}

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

    // Дисплей: якщо не відповідає, працюємо лише з виводом у консоль.
    if (ssd1306::init() == ESP_OK) {
        std::puts("OLED initialization OK");
    } else {
        std::puts("OLED initialization FAILED, serial output only");
    }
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
            const bool has_humidity = (calibration.chip_id == bme280::kBme280Id);
            if (has_humidity) {
                std::printf(" | H = %.2f %%RH", reading.humidity_pct);
            }
            std::puts("");
            std::fflush(stdout);
            show_on_oled(reading, has_humidity);
            vTaskDelay(pdMS_TO_TICKS(kPollPeriodMs));
        }
    }
}
