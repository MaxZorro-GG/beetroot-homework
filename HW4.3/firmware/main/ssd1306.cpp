#include "ssd1306.hpp"
#include <cstdio>
#include "driver/i2c_master.h"

namespace ssd1306 {
namespace {

// --- Піни та параметри шини I2C ---
// SDA дисплея — GPIO8, SCL (на модулі підписано SCK) — GPIO9.
constexpr gpio_num_t kPinSda = GPIO_NUM_8;
constexpr gpio_num_t kPinScl = GPIO_NUM_9;
// Частота SCL, Гц (400 кГц; за потреби можна поставити 100000).
constexpr uint32_t kI2cFreqHz = 400000;
// Автоматичний вибір порту I2C.
constexpr i2c_port_num_t kI2cPortAuto = -1;
// Фільтр коротких завад на лінії, тактів модуля I2C (типове значення 7).
constexpr uint8_t kGlitchIgnoreCnt = 7;
// Таймаут однієї транзакції I2C, мс.
constexpr int kXferTimeoutMs = 100;

// --- Адреси дисплея ---
constexpr uint16_t kAddrDefault = 0x3C;
constexpr uint16_t kAddrAlternate = 0x3D;

// --- Керувальні байти I2C (перший байт передачі) ---
// Наступні байти — команди.
constexpr uint8_t kCtrlCommand = 0x00;
// Наступні байти — дані для відеопам'яті.
constexpr uint8_t kCtrlData = 0x40;

// --- Команди SSD1306 ---
constexpr uint8_t kCmdDisplayOff = 0xAE;
constexpr uint8_t kCmdDisplayOn = 0xAF;
// Дільник тактової частоти та частота генератора (далі йде байт значення).
constexpr uint8_t kCmdClockDiv = 0xD5;
constexpr uint8_t kClockDivValue = 0x80;
// Кількість рядків мультиплексування (далі йде байт значення).
constexpr uint8_t kCmdMuxRatio = 0xA8;
constexpr uint8_t kMuxRatio64 = 0x3F;
// Зсув зображення по вертикалі (далі йде байт значення).
constexpr uint8_t kCmdDisplayOffset = 0xD3;
constexpr uint8_t kDisplayOffsetNone = 0x00;
// Початковий рядок відображення 0 (команда 0x40 | рядок).
constexpr uint8_t kCmdStartLine0 = 0x40;
// Вбудований перетворювач напруги (charge pump), далі байт значення.
constexpr uint8_t kCmdChargePump = 0x8D;
constexpr uint8_t kChargePumpOn = 0x14;
// Режим адресації пам'яті, далі байт значення.
constexpr uint8_t kCmdMemoryMode = 0x20;
constexpr uint8_t kMemoryModeHorizontal = 0x00;
// Перестановка сегментів: стовпець 127 відображається як SEG0.
constexpr uint8_t kCmdSegRemap = 0xA1;
// Напрям сканування COM: від COM[N-1] до COM0.
constexpr uint8_t kCmdComScanDec = 0xC8;
// Конфігурація виводів COM, далі байт значення.
constexpr uint8_t kCmdComPins = 0xDA;
constexpr uint8_t kComPinsAltNoRemap = 0x12;
// Контраст, далі байт значення.
constexpr uint8_t kCmdContrast = 0x81;
constexpr uint8_t kContrastDefault = 0xCF;
// Період попереднього заряду, далі байт значення.
constexpr uint8_t kCmdPrecharge = 0xD9;
constexpr uint8_t kPrechargeInternalPump = 0xF1;
// Рівень VCOMH, далі байт значення.
constexpr uint8_t kCmdVcomh = 0xDB;
constexpr uint8_t kVcomhDefault = 0x40;
// Показувати вміст відеопам'яті (а не всі пікселі увімкненими).
constexpr uint8_t kCmdDisplayFromRam = 0xA4;
// Нормальне (не інвертоване) зображення.
constexpr uint8_t kCmdNormalDisplay = 0xA6;
// Діапазон стовпців, далі початковий і кінцевий стовпець.
constexpr uint8_t kCmdColumnRange = 0x21;
// Діапазон сторінок, далі початкова і кінцева сторінка.
constexpr uint8_t kCmdPageRange = 0x22;

// --- Розміри буферів ---
// Буфер кадру: 128 стовпців x 8 сторінок.
constexpr std::size_t kFrameBufferBytes = static_cast<std::size_t>(kWidth) * kPages;
// Скільки байтів даних передається за одну транзакцію.
constexpr std::size_t kDataChunkBytes = 128;
// Буфер передачі: керувальний байт + порція даних.
constexpr std::size_t kTxBufferBytes = kDataChunkBytes + 1;
// Максимальна довжина послідовності команд ініціалізації.
constexpr std::size_t kMaxInitCommands = 32;

// --- Шрифт 5x7 ---
constexpr uint8_t kFontWidth = 5;
// Крок між символами: 5 стовпців + 1 проміжок.
constexpr uint8_t kFontPitch = 6;
// Діапазон символів у таблиці: від пробілу до 'Z'.
constexpr char kFontFirst = ' ';
constexpr char kFontLast = 'Z';

// Стовпці символів, біт 0 — верхній рядок. Порядок — за кодами ASCII від пробілу.
constexpr uint8_t kFont[][kFontWidth] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, // пробіл
    {0x00, 0x00, 0x5F, 0x00, 0x00}, // !
    {0x00, 0x07, 0x00, 0x07, 0x00}, // "
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, // #
    {0x24, 0x2A, 0x7F, 0x2A, 0x12}, // $
    {0x23, 0x13, 0x08, 0x64, 0x62}, // %
    {0x36, 0x49, 0x55, 0x22, 0x50}, // &
    {0x00, 0x05, 0x03, 0x00, 0x00}, // '
    {0x00, 0x1C, 0x22, 0x41, 0x00}, // (
    {0x00, 0x41, 0x22, 0x1C, 0x00}, // )
    {0x14, 0x08, 0x3E, 0x08, 0x14}, // *
    {0x08, 0x08, 0x3E, 0x08, 0x08}, // +
    {0x00, 0x50, 0x30, 0x00, 0x00}, // ,
    {0x08, 0x08, 0x08, 0x08, 0x08}, // -
    {0x00, 0x60, 0x60, 0x00, 0x00}, // .
    {0x20, 0x10, 0x08, 0x04, 0x02}, // /
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, // 0
    {0x00, 0x42, 0x7F, 0x40, 0x00}, // 1
    {0x42, 0x61, 0x51, 0x49, 0x46}, // 2
    {0x21, 0x41, 0x45, 0x4B, 0x31}, // 3
    {0x18, 0x14, 0x12, 0x7F, 0x10}, // 4
    {0x27, 0x45, 0x45, 0x45, 0x39}, // 5
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, // 6
    {0x01, 0x71, 0x09, 0x05, 0x03}, // 7
    {0x36, 0x49, 0x49, 0x49, 0x36}, // 8
    {0x06, 0x49, 0x49, 0x29, 0x1E}, // 9
    {0x00, 0x36, 0x36, 0x00, 0x00}, // :
    {0x00, 0x56, 0x36, 0x00, 0x00}, // ;
    {0x08, 0x14, 0x22, 0x41, 0x00}, // <
    {0x14, 0x14, 0x14, 0x14, 0x14}, // =
    {0x00, 0x41, 0x22, 0x14, 0x08}, // >
    {0x02, 0x01, 0x51, 0x09, 0x06}, // ?
    {0x32, 0x49, 0x79, 0x41, 0x3E}, // @
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, // A
    {0x7F, 0x49, 0x49, 0x49, 0x36}, // B
    {0x3E, 0x41, 0x41, 0x41, 0x22}, // C
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, // D
    {0x7F, 0x49, 0x49, 0x49, 0x41}, // E
    {0x7F, 0x09, 0x09, 0x09, 0x01}, // F
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, // G
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, // H
    {0x00, 0x41, 0x7F, 0x41, 0x00}, // I
    {0x20, 0x40, 0x41, 0x3F, 0x01}, // J
    {0x7F, 0x08, 0x14, 0x22, 0x41}, // K
    {0x7F, 0x40, 0x40, 0x40, 0x40}, // L
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, // M
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, // N
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, // O
    {0x7F, 0x09, 0x09, 0x09, 0x06}, // P
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, // Q
    {0x7F, 0x09, 0x19, 0x29, 0x46}, // R
    {0x46, 0x49, 0x49, 0x49, 0x31}, // S
    {0x01, 0x01, 0x7F, 0x01, 0x01}, // T
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, // U
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, // V
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, // W
    {0x63, 0x14, 0x08, 0x14, 0x63}, // X
    {0x07, 0x08, 0x70, 0x08, 0x07}, // Y
    {0x61, 0x51, 0x49, 0x45, 0x43}, // Z
};
// Малі літери для одиниць вимірювання.
constexpr uint8_t kGlyphLowerH[kFontWidth] = {0x7F, 0x08, 0x04, 0x04, 0x78};
constexpr uint8_t kGlyphLowerP[kFontWidth] = {0x7C, 0x14, 0x14, 0x14, 0x08};
constexpr uint8_t kGlyphLowerA[kFontWidth] = {0x20, 0x54, 0x54, 0x54, 0x78};
// Символ, який малюється замість невідомого.
constexpr uint8_t kGlyphUnknown[kFontWidth] = {0x02, 0x01, 0x51, 0x09, 0x06};
// Межі малих літер для перетворення у великі.
constexpr char kLowerA = 'a';
constexpr char kLowerZ = 'z';
constexpr char kCaseOffset = 'a' - 'A';

i2c_master_bus_handle_t s_bus = nullptr;
i2c_master_dev_handle_t s_dev = nullptr;
bool s_ready = false;
uint8_t s_frame[kFrameBufferBytes]{};

// Надсилає команди: керувальний байт 0x00 + байти команд.
esp_err_t send_commands(const uint8_t* cmds, std::size_t count)
{
    uint8_t tx[kMaxInitCommands + 1]{};
    if (count > kMaxInitCommands) return ESP_ERR_INVALID_ARG;
    tx[0] = kCtrlCommand;
    for (std::size_t i = 0; i < count; ++i) tx[i + 1] = cmds[i];
    return i2c_master_transmit(s_dev, tx, count + 1, kXferTimeoutMs);
}

// Повертає стовпці символу.
const uint8_t* glyph(char c)
{
    if (c == 'h') return kGlyphLowerH;
    if (c == 'p') return kGlyphLowerP;
    if (c == 'a') return kGlyphLowerA;
    // Інші малі літери малюються як великі.
    if (c >= kLowerA && c <= kLowerZ) c = static_cast<char>(c - kCaseOffset);
    if (c < kFontFirst || c > kFontLast) return kGlyphUnknown;
    return kFont[c - kFontFirst];
}

} // namespace

esp_err_t init()
{
    s_ready = false;
    i2c_master_bus_config_t bus_cfg{};
    bus_cfg.i2c_port = kI2cPortAuto;
    bus_cfg.sda_io_num = kPinSda;
    bus_cfg.scl_io_num = kPinScl;
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = kGlitchIgnoreCnt;
    bus_cfg.flags.enable_internal_pullup = true;
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        std::printf("OLED: I2C bus: %s\n", esp_err_to_name(err));
        return err;
    }

    // Пошук дисплея: спочатку стандартна адреса 0x3C, потім 0x3D.
    uint16_t addr = kAddrDefault;
    if (i2c_master_probe(s_bus, kAddrDefault, kXferTimeoutMs) == ESP_OK) {
        std::printf("OLED: found at 0x%02X\n", unsigned(kAddrDefault));
    } else if (i2c_master_probe(s_bus, kAddrAlternate, kXferTimeoutMs) == ESP_OK) {
        addr = kAddrAlternate;
        std::printf("OLED: found at 0x%02X\n", unsigned(kAddrAlternate));
    } else {
        std::puts("OLED: no answer at 0x3C or 0x3D");
        return ESP_ERR_NOT_FOUND;
    }

    i2c_device_config_t dev_cfg{};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = addr;
    dev_cfg.scl_speed_hz = kI2cFreqHz;
    err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        std::printf("OLED: add device: %s\n", esp_err_to_name(err));
        return err;
    }

    // Послідовність ініціалізації SSD1306 128x64.
    const uint8_t init_cmds[] = {
        kCmdDisplayOff,
        kCmdClockDiv, kClockDivValue,
        kCmdMuxRatio, kMuxRatio64,
        kCmdDisplayOffset, kDisplayOffsetNone,
        kCmdStartLine0,
        kCmdChargePump, kChargePumpOn,
        kCmdMemoryMode, kMemoryModeHorizontal,
        kCmdSegRemap,
        kCmdComScanDec,
        kCmdComPins, kComPinsAltNoRemap,
        kCmdContrast, kContrastDefault,
        kCmdPrecharge, kPrechargeInternalPump,
        kCmdVcomh, kVcomhDefault,
        kCmdDisplayFromRam,
        kCmdNormalDisplay,
        kCmdDisplayOn,
    };
    err = send_commands(init_cmds, sizeof(init_cmds));
    if (err != ESP_OK) {
        std::printf("OLED: init commands: %s\n", esp_err_to_name(err));
        return err;
    }
    clear();
    err = flush();
    if (err != ESP_OK) return err;
    s_ready = true;
    return ESP_OK;
}

bool is_ready()
{
    return s_ready;
}

void clear()
{
    for (std::size_t i = 0; i < kFrameBufferBytes; ++i) s_frame[i] = 0;
}

void draw_text(uint8_t col, uint8_t page, const char* text)
{
    if (text == nullptr || page >= kPages) return;
    uint16_t x = col;
    for (const char* p = text; *p != '\0'; ++p) {
        // Символ не вміщується в рядок — далі не малюємо.
        if (x + kFontWidth > kWidth) break;
        const uint8_t* g = glyph(*p);
        const std::size_t base = static_cast<std::size_t>(page) * kWidth + x;
        for (uint8_t i = 0; i < kFontWidth; ++i) {
            s_frame[base + i] = g[i];
        }
        x = static_cast<uint16_t>(x + kFontPitch);
    }
}

esp_err_t flush()
{
    if (s_dev == nullptr) return ESP_ERR_INVALID_STATE;
    // Горизонтальна адресація: весь екран від стовпця 0 до 127, від сторінки 0 до 7.
    const uint8_t range_cmds[] = {
        kCmdColumnRange, kFirstColumn, static_cast<uint8_t>(kWidth - 1),
        kCmdPageRange, kFirstPage, static_cast<uint8_t>(kPages - 1),
    };
    esp_err_t err = send_commands(range_cmds, sizeof(range_cmds));
    if (err != ESP_OK) return err;

    uint8_t tx[kTxBufferBytes]{};
    tx[0] = kCtrlData;
    for (std::size_t off = 0; off < kFrameBufferBytes; off += kDataChunkBytes) {
        for (std::size_t i = 0; i < kDataChunkBytes; ++i) tx[i + 1] = s_frame[off + i];
        err = i2c_master_transmit(s_dev, tx, kTxBufferBytes, kXferTimeoutMs);
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

} // namespace ssd1306
