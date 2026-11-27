idf_component_register(
    SRCS "Controller.cpp" "DShotSender.cpp" "IMUHandler.cpp" "Input.cpp" "helpers.cpp" "main.cpp"
    REQUIRES esp_driver_mcpwm esp_driver_gpio esp_timer esp_driver_parlio esp_driver_spi
)
