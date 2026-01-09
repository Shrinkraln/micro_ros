#pragma once

#include <sensor_msgs/msg/imu.h>
#include "imu_driver.h"
#include <math.h>
#include <string.h>
#include "esp_timer.h"
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

void imu_adapter_convert(imu_raw_data_t raw,sensor_msgs__msg__Imu *imu_msg);


#ifdef __cplusplus
}
#endif
