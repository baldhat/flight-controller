idf_component_register(
    SRCS "AttitudeController.cpp" "Controller.cpp" "DShotSender.cpp" "IMUHandler.cpp"
         "Input.cpp" "MavlinkConnector.cpp" "helpers.cpp" "main.cpp"
    REQUIRES esp_driver_gpio esp_driver_parlio esp_driver_spi esp_driver_uart esp_timer
)

include(FetchContent)
FetchContent_Declare(mavlink_headers
    GIT_REPOSITORY https://github.com/mavlink/c_library_v2.git
    GIT_TAG c8ced729211dfb304db1bcdedc3a4dee2a482f3e
)
FetchContent_MakeAvailable(mavlink_headers)
target_include_directories(${COMPONENT_LIB} SYSTEM PRIVATE "${mavlink_headers_SOURCE_DIR}")
