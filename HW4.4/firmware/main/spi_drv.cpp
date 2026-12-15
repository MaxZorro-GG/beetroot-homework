#include "spi_drv.hpp"
#include <cstdio>

namespace {
constexpr spi_host_device_t kHost = SPI2_HOST;
// Піни SPI2 на ESP32-S3: SCK — GPIO12, MOSI — GPIO11, MISO — GPIO13, CS — GPIO10.
constexpr int kSck = 12;
constexpr int kMosi = 11;
constexpr int kMiso = 13;
constexpr int kCs = 10;
// Значення «пін не використовується» для ліній Quad/Octal SPI.
constexpr int kPinUnused = -1;
// Глибина черги транзакцій пристрою (використовується полінговий режим).
constexpr int kQueueSize = 1;
// Кількість бітів в одному байті.
constexpr std::size_t kBitsPerByte = 8;
} // namespace

namespace spi_drv {

// #hw-init — шина з окремими MOSI та MISO, без DMA.
bool init_spi(spi_device_handle_t &device, int clock_hz, int mode,
              bool lsb_first, int max_transfer_bytes)
{
    spi_bus_config_t bus{};
    bus.mosi_io_num = kMosi;
    bus.miso_io_num = kMiso;
    bus.sclk_io_num = kSck;
    bus.quadwp_io_num = kPinUnused;
    bus.quadhd_io_num = kPinUnused;
    bus.data4_io_num = kPinUnused;
    bus.data5_io_num = kPinUnused;
    bus.data6_io_num = kPinUnused;
    bus.data7_io_num = kPinUnused;
    bus.max_transfer_sz = max_transfer_bytes;
    esp_err_t err = spi_bus_initialize(kHost, &bus, SPI_DMA_DISABLED);
    if (err != ESP_OK) { std::printf("bus: %s\n", esp_err_to_name(err)); return false; }
    spi_device_interface_config_t dev{};
    dev.clock_speed_hz = clock_hz;
    dev.mode = mode;
    dev.spics_io_num = kCs;
    dev.queue_size = kQueueSize;
    dev.flags = lsb_first ? SPI_DEVICE_BIT_LSBFIRST : 0;
    err = spi_bus_add_device(kHost, &dev, &device);
    if (err != ESP_OK) {
        std::printf("device: %s\n", esp_err_to_name(err));
        spi_bus_free(kHost);
        return false;
    }
    return true;
}

// #hw-transfer — формування повнодуплексної транзакції ESP-IDF.
esp_err_t transfer(spi_device_handle_t device, const uint8_t *tx,
                   uint8_t *rx, std::size_t count)
{
    spi_transaction_t t{};
    t.length = count * kBitsPerByte; // Кількість бітів у count байтах.
    t.rxlength = t.length;
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    return spi_device_polling_transmit(device, &t);
}

} // namespace spi_drv
