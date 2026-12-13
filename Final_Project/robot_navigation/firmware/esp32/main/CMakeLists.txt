# USB 시리얼(UART) 방식일 때만 serial transport 소스를 함께 빌드한다
set(srcs "main.cpp")
if(CONFIG_MICRO_ROS_ESP_UART_TRANSPORT)
    list(APPEND srcs "esp32_serial_transport.c")
endif()

idf_component_register(
    SRCS
        ${srcs}

    INCLUDE_DIRS
        "."

    REQUIRES
        esp_driver_gpio
        esp_driver_uart
        esp_driver_ledc
        esp_timer
        esp_wifi
)
