#include "imu_driver.h"

static const char *TAG = "IMU_DRIVER";

// 简单的 I2C 写寄存器函数
static esp_err_t i2c_write_byte(uint8_t reg_addr, uint8_t data) {
    uint8_t write_buf[2] = {reg_addr, data};
    return i2c_master_write_to_device(I2C_MASTER_NUM, ICM42670P_ADDR, write_buf, sizeof(write_buf), 1000 / portTICK_PERIOD_MS);
}

// 简单的 I2C 读寄存器函数
static esp_err_t i2c_read_bytes(uint8_t reg_addr, uint8_t *data, size_t len) {
    return i2c_master_write_read_device(I2C_MASTER_NUM, ICM42670P_ADDR, &reg_addr, 1, data, len, 1000 / portTICK_PERIOD_MS);
}

esp_err_t imu_driver_init(void)
{
    // 1. 初始化 ESP32 I2C 总线
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_MASTER_NUM, &conf));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_MASTER_NUM, conf.mode, I2C_MASTER_RX_BUF_DISABLE, I2C_MASTER_TX_BUF_DISABLE, 0));

    ESP_LOGI(TAG, "I2C Initialized");

    // 2. 检查 WHO_AM_I (确认设备存在)
    uint8_t who_am_i = 0;
    esp_err_t ret = i2c_read_bytes(REG_WHO_AM_I, &who_am_i, 1);
    if (ret != ESP_OK || who_am_i != 0x67) { // 0x67 是 ICM-42670-P 的默认 ID
        ESP_LOGE(TAG, "Device not found! WHO_AM_I: 0x%02x", who_am_i);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "ICM-42670-P Found! ID: 0x%02x", who_am_i);

    // 3. 唤醒传感器 (重要！)
    // ICM-42670-P 默认是睡眠的。
    // PWR_MGMT0 (0x1F): Bit 3:2 Gyro Mode (11=LN), Bit 1:0 Accel Mode (11=LN)
    // 写入 0x0F (二进制 0000 1111) 开启陀螺仪和加速度计的低噪声模式
    ret = i2c_write_byte(REG_PWR_MGMT0, 0x0F);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to wake up sensor");
        return ret;
    }
    
    // (可选) 配置量程，这里假设使用默认值或者你需要手动写入 ACCEL_CONFIG0 / GYRO_CONFIG0
    // 如果不配置，请根据 Datasheet 确认默认灵敏度并修改上面的宏定义

    vTaskDelay(pdMS_TO_TICKS(50)); // 等待传感器稳定
    ESP_LOGI(TAG, "Sensor initialized and woken up");
    
    return ESP_OK;
}


esp_err_t imu_driver_read(imu_raw_data_t *out)
{
    // ICM-42670-P 的数据寄存器是连续的：
    // Accel X (2B), Accel Y (2B), Accel Z (2B), Gyro X (2B), Gyro Y (2B), Gyro Z (2B)
    // 虽然地址看起来不连续 (0x0B...0x10, 然后 0x11...0x16)，但通常可以通过连续读操作
    // 注意：有些 ICM 系列可能需要分两次读，这里为了稳妥，我们分两次读 Accel 和 Gyro
    
    uint8_t raw_acc[6];
    uint8_t raw_gyro[6];
    
    // 读取加速度
    esp_err_t ret = i2c_read_bytes(REG_ACCEL_DATA_X1, raw_acc, 6);
    if (ret != ESP_OK) return ret;

    // 读取角速度
    ret = i2c_read_bytes(REG_GYRO_DATA_X1, raw_gyro, 6);
    if (ret != ESP_OK) return ret;

    // 转换数据 (大端模式：高位在前)
    int16_t ax = (int16_t)((raw_acc[0] << 8) | raw_acc[1]);
    int16_t ay = (int16_t)((raw_acc[2] << 8) | raw_acc[3]);
    int16_t az = (int16_t)((raw_acc[4] << 8) | raw_acc[5]);

    int16_t gx = (int16_t)((raw_gyro[0] << 8) | raw_gyro[1]);
    int16_t gy = (int16_t)((raw_gyro[2] << 8) | raw_gyro[3]);
    int16_t gz = (int16_t)((raw_gyro[4] << 8) | raw_gyro[5]);

    // 转换为物理量 (并处理坐标系方向，根据实际安装方向可能需要交换 XY 或取反)
    out->acc_x = (float)ax / ACCEL_SENSITIVITY; // 单位 g
    out->acc_y = (float)ay / ACCEL_SENSITIVITY;
    out->acc_z = (float)az / ACCEL_SENSITIVITY;

    out->gyro_x = (float)gx / GYRO_SENSITIVITY; // 单位 dps (度/秒)
    out->gyro_y = (float)gy / GYRO_SENSITIVITY;
    out->gyro_z = (float)gz / GYRO_SENSITIVITY;

    return ESP_OK;
}