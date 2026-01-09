#include "uros_transport.h"
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/imu.h>
#include <rosidl_runtime_c/string_functions.h> // 引入字符串辅助函数

static rcl_node_t node;
static rcl_publisher_t imu_pub;
static rclc_support_t support;
static rcl_allocator_t allocator;
static rclc_executor_t executor;
//static sensor_msgs__msg__Imu imu_msg; // 建议放在这里作为静态变量，不要暴露全局

const char *TAG = "UROS_TRANSPORT";
#define IMU_TOPIC "/imu/data"

// 定义一个“硬性”检查宏，用于不可恢复的错误
#define RCCHECK(fn) do { \
    rcl_ret_t rc = fn; \
    if (rc != RCL_RET_OK) { \
        ESP_LOGE(TAG, "Fatal Error at line %d: %d", __LINE__, (int)rc); \
        return; \
    } \
} while(0)

void uros_transport_init(void)
{
    allocator = rcl_get_default_allocator();
    
    // 初始化消息结构体内存
    sensor_msgs__msg__Imu__init(&imu_msg);
    // 使用官方辅助函数分配字符串内存，更安全
    rosidl_runtime_c__String__assign(&imu_msg.header.frame_id, "imu_link");

    rcl_ret_t ret;
    int retry_count = 0;

    // === 重试连接逻辑 (不使用 RETURN 的宏) ===
    do {
        retry_count++;
        rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
        
        // 1. 初始化选项
        ret = rcl_init_options_init(&init_options, allocator);
        if (ret != RCL_RET_OK) goto retry_wait;

        // 2. 设置 IP
        rmw_init_options_t* rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
        ret = rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, rmw_options);
        if (ret != RCL_RET_OK) goto retry_wait;

        // 3. 尝试连接
        ret = rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
        
        if (ret == RCL_RET_OK) {
            // 连接成功，跳出循环
            break;
        }

    retry_wait:
        ESP_LOGW(TAG, "Agent connection failed (Try %d). Retrying...", retry_count);
        // 清理 options 防止内存泄漏
        rcl_init_options_fini(&init_options);
        vTaskDelay(pdMS_TO_TICKS(1000));

    } while (1); // 死循环直到连接成功

    ESP_LOGI(TAG, "Micro-ROS Agent Connected!");

    // === 节点和发布者初始化 (一旦连上，这里失败概率极低，可用 RCCHECK) ===
    
    RCCHECK(rclc_node_init_default(&node, "esp32s3_node", "", &support));

    RCCHECK(rclc_publisher_init_best_effort(
        &imu_pub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
        IMU_TOPIC));

    // 如果你不使用 Subscriber 或 Timer，其实 executor 只要 init 就行，不用 add
    RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
}

// 接收转换好的数据并发布
// 建议：传入转换好的数据，在这里填充 msg，实现数据与传输分离
void uros_publish_imu()
{
    //更新时间戳
    int64_t time_ns = rmw_uros_epoch_nanos();
    imu_msg.header.stamp.sec = time_ns / 1000000000ULL;
    imu_msg.header.stamp.nanosec = time_ns % 1000000000ULL;

    //
    rcl_ret_t ret = rcl_publish(&imu_pub, &imu_msg, NULL);
    if (ret != RCL_RET_OK) {
        ESP_LOGE(TAG, "Publish failed: %d", (int)ret);
    }
}

void uros_spin_once(void){
    // 10ms 的超时处理
    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
}