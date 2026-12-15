#include "bme280.hpp"
#include <cstdio>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace bme280 {
namespace {
// --- Службові біти першого байта SPI-транзакції ---
// Біт 7 першого байта: 1 — читання, 0 — запис.
constexpr uint8_t kReadMask = 0x80;
constexpr uint8_t kWriteMask = 0x7F;
// Розмір командного байта (адреса регістра) перед даними.
constexpr std::size_t kCommandBytes = 1;

// --- Регістри BME280 та їхні значення ---
// Регістр ідентифікатора чіпа (0x60 — BME280, 0x58 — BMP280).
constexpr uint8_t kIdRegister = 0xD0;
// Регістр програмного скидання та значення, що запускає скид.
constexpr uint8_t kRegReset = 0xE0;
constexpr uint8_t kResetValue = 0xB6;
// Регістр статусу та маска біта im_update (1 — триває копіювання NVM).
constexpr uint8_t kRegStatus = 0xF3;
constexpr uint8_t kStatusImUpdate = 0x01;
// Перший регістр калібрування температури і тиску (T1…T3, P1…P9, H1).
constexpr uint8_t kRegCalibTp = 0x88;
// Довжина блока калібрування: BME280 — 26 байтів, BMP280 — 24 байти.
constexpr std::size_t kCalibTpLenBme = 26;
constexpr std::size_t kCalibTpLenBmp = 24;
// Перший регістр калібрування вологості (H2…H6) та довжина блока.
constexpr uint8_t kRegCalibH = 0xE1;
constexpr std::size_t kCalibHLen = 7;
// Регістр ctrl_hum та значення: oversampling вологості ×1 (osrs_h = 001).
constexpr uint8_t kRegCtrlHum = 0xF2;
constexpr uint8_t kCtrlHumX1 = 0x01;
// Регістр ctrl_meas та значення 0x25 = 001 001 01:
// osrs_t = ×1, osrs_p = ×1, mode = 01 (forced).
constexpr uint8_t kRegCtrlMeas = 0xF4;
constexpr uint8_t kCtrlMeasForced = 0x25;
// Перший регістр даних (тиск, температура, вологість) та довжина блока:
// BME280 — 8 байтів, BMP280 — 6 байтів.
constexpr uint8_t kRegData = 0xF7;
constexpr std::size_t kDataLenBme = 8;
constexpr std::size_t kDataLenBmp = 6;
// Значення 20-бітного результату, яке означає «вимірювання пропущене».
constexpr uint32_t kAdcSkipped = 0x80000;

// --- Часові параметри ---
// Опитування біта im_update після скидання: кількість спроб і пауза між ними.
constexpr uint8_t kResetPollAttempts = 10;
constexpr uint32_t kResetPollDelayMs = 10;
// Очікування завершення вимірювання в forced-режимі.
constexpr uint32_t kMeasDelayMs = 20;

// --- Розташування полів у блоках калібрування (зсув у байтах) ---
// Блок 0x88: T1 (u16), T2, T3, P1 (u16), P2…P9 — кожне по 2 байти.
constexpr std::size_t kOffT1 = 0;
constexpr std::size_t kOffT2 = 2;
constexpr std::size_t kOffT3 = 4;
constexpr std::size_t kOffP1 = 6;
constexpr std::size_t kOffP2 = 8;
constexpr std::size_t kOffP3 = 10;
constexpr std::size_t kOffP4 = 12;
constexpr std::size_t kOffP5 = 14;
constexpr std::size_t kOffP6 = 16;
constexpr std::size_t kOffP7 = 18;
constexpr std::size_t kOffP8 = 20;
constexpr std::size_t kOffP9 = 22;
// H1 лежить в регістрі 0xA1, тобто на зсуві 25 від 0x88.
constexpr std::size_t kOffH1 = 25;
// Блок 0xE1: H2 (2 байти), H3, H4/H5 (упаковані зі спільним байтом), H6.
constexpr std::size_t kOffH2 = 0;
constexpr std::size_t kOffH3 = 2;
constexpr std::size_t kOffH4Msb = 3;
constexpr std::size_t kOffH45Shared = 4;
constexpr std::size_t kOffH5Msb = 5;
constexpr std::size_t kOffH6 = 6;

// --- Розбір бітових полів ---
constexpr uint8_t kBitsPerByte = 8;
constexpr uint8_t kWidth8 = 8;
constexpr uint8_t kWidth12 = 12;
constexpr uint8_t kWidth16 = 16;
// Тетрада (4 біти): маска і зсув для H4/H5 у спільному байті 0xE5.
constexpr uint8_t kNibbleMask = 0x0F;
constexpr uint8_t kNibbleShift = 4;
// Зсуви для складання 20-бітного результату: msb << 12, lsb << 4, xlsb >> 4.
constexpr uint8_t kAdcMsbShift = 12;
constexpr uint8_t kAdcLsbShift = 4;
constexpr uint8_t kAdcXlsbShift = 4;
// Зсув (у байтах) температури та вологості у блоці даних 0xF7.
constexpr std::size_t kOffRawTemp = 3;
constexpr std::size_t kOffRawHumMsb = 6;
constexpr std::size_t kOffRawHumLsb = 7;

// Перерахунок Па → гПа.
constexpr double kPaPerHpa = 100.0;

// SPI read: біт 7 = 1; решта бітів — адреса регістра.
// Один кадр під спільним CS: команда + count dummy-байтів.
esp_err_t read_registers(spi_device_handle_t sensor, uint8_t first,
                         uint8_t* data, std::size_t count)
{
    if (data == nullptr || count == 0 || count > kMaxFrameBytes - kCommandBytes)
        return ESP_ERR_INVALID_ARG;
    uint8_t tx[kMaxFrameBytes]{};
    uint8_t rx[kMaxFrameBytes]{};
    tx[0] = static_cast<uint8_t>(first | kReadMask);
    const esp_err_t err = spi_drv::transfer(sensor, tx, rx, count + kCommandBytes);
    if (err == ESP_OK) {
        for (std::size_t i = 0; i < count; ++i) data[i] = rx[i + kCommandBytes];
    }
    return err;
}

// SPI write: біт 7 = 0. Наприклад, запис у 0xF4: MOSI 0x74, value.
esp_err_t write_register(spi_device_handle_t sensor, uint8_t reg, uint8_t value)
{
    const uint8_t tx[] = {static_cast<uint8_t>(reg & kWriteMask), value};
    uint8_t rx[sizeof(tx)]{};
    return spi_drv::transfer(sensor, tx, rx, sizeof(tx));
}
} // namespace

// #bme-read — читання регістра ID.
esp_err_t read_chip_id(spi_device_handle_t sensor, uint8_t& id)
{
    return read_registers(sensor, kIdRegister, &id, 1);
}

// Два байти little-endian (молодший байт першим) → uint16_t.
inline uint16_t u16_le(const uint8_t* bytes)
{
    return uint16_t(bytes[0] | (uint16_t(bytes[1]) << kBitsPerByte));
}

// Значення шириною width біт у додатковому коді → int16_t.
inline int16_t signed_value(uint16_t bits, uint8_t width)
{
    const int32_t sign_bit = 1 << (width - 1);
    return int16_t((bits & sign_bit) ? int32_t(bits) - (sign_bit << 1) : bits);
}

inline int16_t s16_le(const uint8_t* bytes)
{
    return signed_value(u16_le(bytes), kWidth16);
}

esp_err_t configure_bme280(spi_device_handle_t sensor, BmeCalibration& calibration)
{
    uint8_t id = 0;
    esp_err_t err = read_chip_id(sensor, id);
    if (err != ESP_OK) return err;
    std::printf("Chip ID: 0x%02X\n", unsigned(id));
    if (id != kBme280Id && id != kBmp280Id) return ESP_ERR_INVALID_RESPONSE;
    const bool hasHumidity = (id == kBme280Id);
    err = write_register(sensor, kRegReset, kResetValue); // Програмний скид, датчик переходить у sleep.
    if (err != ESP_OK) return err;

    uint8_t status = 0;
    for (uint8_t attempt = 0; attempt < kResetPollAttempts; ++attempt) {
        vTaskDelay(pdMS_TO_TICKS(kResetPollDelayMs) + 1);
        err = read_registers(sensor, kRegStatus, &status, 1);
        if (err != ESP_OK) return err;
        if ((status & kStatusImUpdate) == 0) {
            break;  // im_update = 0: копіювання калібрування завершено.
        }
    }
    if (status & kStatusImUpdate) return ESP_ERR_TIMEOUT;

    uint8_t tp[kCalibTpLenBme]{};
    uint8_t h[kCalibHLen]{};
    err = read_registers(sensor, kRegCalibTp, tp,
                         hasHumidity ? kCalibTpLenBme : kCalibTpLenBmp);
    if (err != ESP_OK) return err;
    if (hasHumidity) {
        err = read_registers(sensor, kRegCalibH, h, sizeof(h)); // H2…H6.
        if (err != ESP_OK) return err;
    }
    calibration = {
        u16_le(tp + kOffT1), s16_le(tp + kOffT2), s16_le(tp + kOffT3),
        u16_le(tp + kOffP1), s16_le(tp + kOffP2), s16_le(tp + kOffP3),
        s16_le(tp + kOffP4), s16_le(tp + kOffP5), s16_le(tp + kOffP6),
        s16_le(tp + kOffP7), s16_le(tp + kOffP8), s16_le(tp + kOffP9),
        tp[kOffH1], s16_le(h + kOffH2), h[kOffH3],
        // H4 = E4[11:4] | E5[3:0]; H5 = E6[11:4] | E5[7:4].
        signed_value(uint16_t((uint16_t(h[kOffH4Msb]) << kNibbleShift)
                              | (h[kOffH45Shared] & kNibbleMask)), kWidth12),
        signed_value(uint16_t((uint16_t(h[kOffH5Msb]) << kNibbleShift)
                              | (h[kOffH45Shared] >> kNibbleShift)), kWidth12),
        int8_t(signed_value(h[kOffH6], kWidth8)), id
    };
    if (calibration.p1 == 0) return ESP_ERR_INVALID_RESPONSE;
    if (hasHumidity) {
        err = write_register(sensor, kRegCtrlHum, kCtrlHumX1); // Вологість ×1.
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

// 20-бітне значення з трьох байтів: msb << 12 | lsb << 4 | xlsb >> 4.
inline uint32_t unpack_20bit(const uint8_t* bytes)
{
    return (uint32_t(bytes[0]) << kAdcMsbShift) | (uint32_t(bytes[1]) << kAdcLsbShift)
         | (bytes[2] >> kAdcXlsbShift);
}

esp_err_t read_bme280(spi_device_handle_t sensor, const BmeCalibration& c,
                             BmeReading& reading)
{
    esp_err_t err = write_register(sensor, kRegCtrlMeas, kCtrlMeasForced); // T ×1, P ×1, forced-режим.
    if (err != ESP_OK) return err;
    // За ×1 для T/P/H верхня оцінка за формулою Bosch становить 9,3 мс.
    vTaskDelay(pdMS_TO_TICKS(kMeasDelayMs) + 1);

    uint8_t raw[kDataLenBme]{};
    const bool hasHumidity = (c.chip_id == kBme280Id);
    err = read_registers(sensor, kRegData, raw, hasHumidity ? kDataLenBme : kDataLenBmp);
    if (err != ESP_OK) return err;
    const double adc_p = unpack_20bit(raw);
    const double adc_t = unpack_20bit(raw + kOffRawTemp);

    if (adc_p == kAdcSkipped || adc_t == kAdcSkipped) return ESP_ERR_INVALID_RESPONSE;

    // Компенсація за моделлю Bosch BME280, Appendix A (double-версія).
    // Числові константи нижче (16384, 131072, 8192, 1024, 64000, 32768,
    // 524288, 6250, 2147483648, 76800, 67108864, 5120 тощо) є частиною
    // формули з даташита Bosch, тому залишені в тексті без іменування.
    const double t_delta = adc_t / 131072.0 - c.t1 / 8192.0;
    const double t_fine = (adc_t / 16384.0 - c.t1 / 1024.0) * c.t2
                        + t_delta * t_delta * c.t3;
    double p_base = t_fine / 2.0 - 64000.0;
    double p_offset = p_base * p_base * c.p6 / 32768.0;
    p_offset = p_offset + p_base * c.p5 * 2.0;
    p_offset = p_offset / 4.0 + c.p4 * 65536.0;
    p_base = (c.p3 * p_base * p_base / 524288.0 + c.p2 * p_base) / 524288.0;
    const double p_gain = (1.0 + p_base / 32768.0) * c.p1;
    if (p_gain == 0.0) return ESP_ERR_INVALID_RESPONSE;
    double pressure_pa = ((1048576.0 - adc_p) - p_offset / 4096.0) * 6250.0 / p_gain;
    pressure_pa += (c.p9 * pressure_pa * pressure_pa / 2147483648.0
                    + pressure_pa * c.p8 / 32768.0 + c.p7) / 16.0;

    double humidity = 0.0;
    if (hasHumidity) {
        const double adc_h = (uint16_t(raw[kOffRawHumMsb]) << kBitsPerByte) | raw[kOffRawHumLsb];
        const double h_temp = t_fine - 76800.0;
        humidity = (adc_h - (c.h4 * 64.0 + c.h5 / 16384.0 * h_temp))
                        * (c.h2 / 65536.0 * (1.0 + c.h6 / 67108864.0 * h_temp
                        * (1.0 + c.h3 / 67108864.0 * h_temp)));
        humidity *= 1.0 - c.h1 * humidity / 524288.0;
        if (humidity < 0.0) {
            humidity = 0.0;
        }
        if (humidity > 100.0) {
            humidity = 100.0;
        }
    }
    reading = {t_fine / 5120.0, pressure_pa / kPaPerHpa, humidity};
    return ESP_OK;
}

} // namespace bme280
