#pragma once

#include <cstddef>
#include <cstdint>
#include "esp_err.h"

// Драйвер OLED-дисплея SSD1306 128x64 по I2C (ESP-IDF, новий драйвер i2c_master).
namespace ssd1306 {

// Розміри дисплея.
constexpr uint8_t kWidth = 128;
constexpr uint8_t kHeight = 64;
// Одна «сторінка» — 8 рядків пікселів по вертикалі.
constexpr uint8_t kPageHeight = 8;
constexpr uint8_t kPages = kHeight / kPageHeight;
// Перший стовпець і перша сторінка екрана.
constexpr uint8_t kFirstColumn = 0;
constexpr uint8_t kFirstPage = 0;

// Створює шину I2C, шукає дисплей (0x3C, інакше 0x3D) та виконує ініціалізацію.
esp_err_t init();
// true, якщо дисплей знайдено та ініціалізовано.
bool is_ready();
// Очищає буфер кадру (на дисплей потрапляє лише після flush()).
void clear();
// Малює рядок ASCII шрифтом 5x7, починаючи зі стовпця col (у пікселях) та сторінки page (0..7).
void draw_text(uint8_t col, uint8_t page, const char* text);
// Передає буфер кадру на дисплей.
esp_err_t flush();

} // namespace ssd1306
