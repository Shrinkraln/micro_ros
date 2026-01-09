#include "imu_adapter.h"
// 1. 定义 Mahony 算法参数
// ========================================================================================
#define Kp 10.0f            // 比例增益：控制加速度计修正陀螺仪的速度
#define Ki 0.005f           // 积分增益：消除陀螺仪的零点漂移
#define sampleFreq 100.0f   // 采样频率 (Hz)，必须与你的 main 循环延时一致 (10ms)

// 全局变量保存当前姿态 (四元数)
static float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f; 
static float integralFBx = 0.0f,  integralFBy = 0.0f, integralFBz = 0.0f; // 积分误差项
static int64_t last_time = 0; // 用于计算 dt

// 快速平方根倒数算法 (经典的 Quake III 算法，计算速度极快)
float invSqrt(float x) {
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long*)&y;
    i = 0x5f3759df - (i >> 1);
    y = *(float*)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}

// ========================================================================================
// 2. Mahony 6轴 姿态解算核心函数
// gx, gy, gz: 弧度/秒
// ax, ay, az: 加速度 (单位不限，只要归一化即可)
// dt: 采样周期 (秒)
// ========================================================================================
void MahonyAHRSupdateIMU(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
    float recipNorm;
    float halfvx, halfvy, halfvz;
    float halfex, halfey, halfez;
    float qa, qb, qc;

    // 如果加速度计读数为0（自由落体），则无法计算姿态，直接返回
    if (!((ax != 0.0f) && (ay != 0.0f) && (az != 0.0f))) return;

    // 1. 对加速度数据归一化
    recipNorm = invSqrt(ax * ax + ay * ay + az * az);
    ax *= recipNorm;
    ay *= recipNorm;
    az *= recipNorm;

    // 2. 估算重力方向 (参考系转到机体坐标系)
    halfvx = q1 * q3 - q0 * q2;
    halfvy = q0 * q1 + q2 * q3;
    halfvz = q0 * q0 - 0.5f + q3 * q3;

    // 3. 计算误差 (重力方向 与 加速度计测量方向 的叉积)
    halfex = (ay * halfvz - az * halfvy);
    halfey = (az * halfvx - ax * halfvz);
    halfez = (ax * halfvy - ay * halfvx);

    // 4. 计算并应用积分反馈 (消除陀螺仪漂移)
    if (Ki > 0.0f) {
        integralFBx += Ki * halfex * dt;
        integralFBy += Ki * halfey * dt;
        integralFBz += Ki * halfez * dt;
        gx += integralFBx;
        gy += integralFBy;
        gz += integralFBz;
    } else {
        integralFBx = 0.0f;
        integralFBy = 0.0f;
        integralFBz = 0.0f;
    }

    // 5. 应用比例反馈
    gx += Kp * halfex;
    gy += Kp * halfey;
    gz += Kp * halfez;

    // 6. 一阶龙格库塔法更新四元数
    gx *= (0.5f * dt);
    gy *= (0.5f * dt);
    gz *= (0.5f * dt);
    qa = q0;
    qb = q1;
    qc = q2;
    q0 += (-qb * gx - qc * gy - q3 * gz);
    q1 += (qa * gx + qc * gz - q3 * gy);
    q2 += (qa * gy - qb * gz + q3 * gx);
    q3 += (qa * gz + qb * gy - qc * gx);

    // 7. 四元数归一化
    recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    q0 *= recipNorm;
    q1 *= recipNorm;
    q2 *= recipNorm;
    q3 *= recipNorm;
}

// ========================================================================================
// 3. 适配器接口实现
// ========================================================================================
void imu_adapter_convert(imu_raw_data_t raw, sensor_msgs__msg__Imu *imu_msg)
{
    // --- 1. 转换物理单位 ---
    // 线加速度：g -> m/s²
    imu_msg->linear_acceleration.x = raw.acc_x * 9.80665f;
    imu_msg->linear_acceleration.y = raw.acc_y * 9.80665f;
    imu_msg->linear_acceleration.z = raw.acc_z * 9.80665f;

    // 角速度：deg/s -> rad/s
    float gyro_rad_x = raw.gyro_x * (M_PI / 180.0f);
    float gyro_rad_y = raw.gyro_y * (M_PI / 180.0f);
    float gyro_rad_z = raw.gyro_z * (M_PI / 180.0f);

    imu_msg->angular_velocity.x = gyro_rad_x;
    imu_msg->angular_velocity.y = gyro_rad_y;
    imu_msg->angular_velocity.z = gyro_rad_z;

    // --- 2. 计算姿态 (新增) ---
    
    // 计算真实的时间间隔 dt
    int64_t current_time = esp_timer_get_time();
    float dt = 0.01f; // 默认 10ms
    if (last_time != 0) {
        dt = (float)(current_time - last_time) / 1000000.0f;
    }
    last_time = current_time;

    // 运行 Mahony 算法
    // 注意：这里需要根据实际安装方向调整 ax, ay, az 的符号
    MahonyAHRSupdateIMU(gyro_rad_x, gyro_rad_y, gyro_rad_z, 
                        raw.acc_x, raw.acc_y, raw.acc_z, 
                        dt);

    // --- 3. 填充 ROS 消息 ---
    
    // 现在我们提供姿态数据了，协方差设为 0 (表示未知但有数据)
    imu_msg->orientation_covariance[0] = 0.0f; 
    
    imu_msg->orientation.w = q0;
    imu_msg->orientation.x = q1;
    imu_msg->orientation.y = q2;
    imu_msg->orientation.z = q3;
}