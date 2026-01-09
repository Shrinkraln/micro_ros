#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rcl/rcl.h"
#include "esp_wifi.h"
#include <uros_network_interfaces.h>
#include <rclc/executor.h>
#include "uros_transport.h"
#include "imu_driver.h"
#include "imu_adapter.h"
#include "esp_log.h"
#include <rmw_microros/rmw_microros.h>

//msg可全局变量多个文件访问，其他建议传参修改
sensor_msgs__msg__Imu imu_msg;

void app_main(void)
{
#if defined(CONFIG_MICRO_ROS_ESP_NETIF_WLAN)
    uros_network_interface_initialize();
    esp_wifi_set_ps(WIFI_PS_NONE);
#endif

    imu_driver_init();
    
    // 初始化传输层 (内部会阻塞直到连上 Agent)
    uros_transport_init(); 
    
    // 因为 transport_init 内部已经确保连上了，这里的 ping 其实可以省略
    // 但保留作为双重检查也可以
    
    imu_raw_data_t raw_data;
    while (1) {
        // 1. 读取硬件
        imu_driver_read(&raw_data);
        
        // 2. 转换数据
        imu_adapter_convert(raw_data, &imu_msg);
        
        // 3. 发布数据
        uros_publish_imu();
        
        // 4. 处理回调
        uros_spin_once();
        
        // 5. 频率控制
        // 如果要 100Hz，应该是 10ms
        vTaskDelay(pdMS_TO_TICKS(10)); 
    }
}