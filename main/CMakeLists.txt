idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        freertos
        esp_wifi
        micro_ros_espidf_component
        uros_transport
        imu_driver
        imu_adapter
)
