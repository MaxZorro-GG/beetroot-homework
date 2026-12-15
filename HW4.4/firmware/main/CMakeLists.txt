idf_component_register(
    SRCS "main.cpp" "spi_drv.cpp" "bme280.cpp"
    PRIV_INCLUDE_DIRS "../include"
    PRIV_REQUIRES esp_driver_spi freertos
)
