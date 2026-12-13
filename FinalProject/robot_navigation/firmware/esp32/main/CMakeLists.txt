idf_component_register(
    SRCS
        "main.cpp"

    INCLUDE_DIRS
        "."

    REQUIRES
        esp_driver_uart
        esp_driver_ledc
        esp_driver_pcnt
        esp_timer
)
