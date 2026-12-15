#pragma once

#include <cstddef>
#include <cstdint>
#include "driver/spi_master.h"
#include "esp_err.h"

namespace spi_drv {

// #hw-init — створення шини SPI2 та пристрою.
// clock_hz — частота у Гц; mode — 0..3; lsb_first — порядок бітів.
// max_transfer_bytes — максимальний розмір кадру у байтах.
bool init_spi(spi_device_handle_t &device, int clock_hz, int mode,
              bool lsb_first, int max_transfer_bytes);

// #hw-transfer — одночасна передача та приймання count байтів.
// tx і rx — адреси буферів; функція повертається після завершення обміну.
esp_err_t transfer(spi_device_handle_t device, const uint8_t *tx,
                   uint8_t *rx, std::size_t count);

} // namespace spi_drv
