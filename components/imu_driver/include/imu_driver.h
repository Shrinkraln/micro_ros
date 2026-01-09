#pragma once

#ifdef __cplusplus
extern "C" {
#endif
#include <esp_log.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c.h"
#include <math.h>
#include "freertos/task.h"
#include "freertos/FreeRTOS.h"
// === I2C 引脚配置 (请根据你的实际接线修改这里) ===
#define I2C_MASTER_SCL_IO           39      /*!< SCL 引脚 */
#define I2C_MASTER_SDA_IO           40      /*!< SDA 引脚 */
#define I2C_MASTER_NUM              0      /*!< I2C 端口号 */
#define I2C_MASTER_FREQ_HZ          400000 /*!< I2C 频率 400kHz */
#define I2C_MASTER_TX_BUF_DISABLE   0      /*!< I2C master doesn't need buffer */
#define I2C_MASTER_RX_BUF_DISABLE   0      /*!< I2C master doesn't need buffer */

// === ICM-42670-P 寄存器地址 ===
#define ICM42670P_ADDR          0x68 // AD0 = 0 (如果 AD0 接高电平则是 0x69)
#define REG_WHO_AM_I            0x75
#define REG_PWR_MGMT0           0x1F // 电源管理
#define REG_ACCEL_DATA_X1       0x0B // 加速度数据起始地址
#define REG_GYRO_DATA_X1        0x11 // 角速度数据起始地址

// === 灵敏度 (Sensitivity) ===
// 假设 Accel 配置为 +/- 16g (2048 LSB/g)
// 假设 Gyro 配置为 +/- 2000 dps (16.4 LSB/dps)
// 注意：这取决于初始化时的配置，默认通常是最大量程
#define ACCEL_SENSITIVITY       2048.0f 
#define GYRO_SENSITIVITY        16.4f


// 定义数据结构：直接存储物理量 (g 和 deg/s)
typedef struct {
    float acc_x;
    float acc_y;
    float acc_z;
    float gyro_x;
    float gyro_y;
    float gyro_z;
} imu_raw_data_t;

// 初始化函数
esp_err_t imu_driver_init(void);

// 读取函数
esp_err_t imu_driver_read(imu_raw_data_t *out);


#ifdef __cplusplus
}
#endif
