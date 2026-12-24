idf_component_register(
    SRCS "main.cpp"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_spi esp_driver_ledc esp_driver_gpio esp_driver_i2s esp32-camera human_face_detect
)
