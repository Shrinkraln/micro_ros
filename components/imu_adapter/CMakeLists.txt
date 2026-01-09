idf_component_register(
    SRCS "imu_adapter.c"
    INCLUDE_DIRS "include"
    REQUIRES imu_driver micro_ros_espidf_component esp_timer imu_driver
)
