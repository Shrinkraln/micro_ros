//防止头文件重复包含，相当于传统的ifndef define endif
#pragma once
//.h文件是main和components的接口，在接口中使用了sensor_msgs__msg__Imu数据类型定义，需要引用此头文件
#include <sensor_msgs/msg/imu.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <uros_network_interfaces.h>
#include "esp_log.h"
#include "sensor_msgs/msg/imu.h"
#include <rmw_microros/rmw_microros.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rmw_microros/time_sync.h"

//如果编译期是c++，告诉下列的函数按照c导出
#ifdef __cplusplus
extern "C" {
#endif
//定义函数，在创建组件之前也是完整的文件
//uros_transport.c文件里面定义的函数可以给main.c文件调用
void uros_transport_init(void);
void uros_publish_imu(void);
void uros_spin_once(void);

extern sensor_msgs__msg__Imu imu_msg;
#ifdef __cplusplus
}
#endif
