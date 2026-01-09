idf_component_register(
    SRCS "imu_driver.c"
    INCLUDE_DIRS "include"
    REQUIRES driver esp_timer esp_common
)
