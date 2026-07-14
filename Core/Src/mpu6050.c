/**
 * @file mpu6050.c
 * @brief MPU6050 IMU Driver for Self-Balancing Robot
 *
 * Handles:
 * - MPU6050 initialization and configuration
 * - Raw data reading (accelerometer and gyroscope)
 * - Angle calculation from accelerometer
 * - Complementary filter for sensor fusion
 */

#include "balance_robot.h"


HAL_StatusTypeDef MPU6050_Init(void)
{
    HAL_StatusTypeDef status;
    uint8_t check;
    uint8_t data;


    status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU6050_WHO_AM_I, 1, &check, 1, 100);
    if (status != HAL_OK || check != 0x68) {
        return HAL_ERROR;
    }
    data = 0x00;
    status = HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_PWR_MGMT_1, 1, &data, 1, 100);
    if (status != HAL_OK) return HAL_ERROR;

    HAL_Delay(100);
    data = 0x09;
    status = HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_SMPLRT_DIV, 1, &data, 1, 100);
    if (status != HAL_OK) return HAL_ERROR;

    data = 0x03;
    status = HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_CONFIG, 1, &data, 1, 100);
    if (status != HAL_OK) return HAL_ERROR;

    data = 0x00;
    status = HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_GYRO_CONFIG, 1, &data, 1, 100);
    if (status != HAL_OK) return HAL_ERROR;


    data = 0x00;
    status = HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, MPU6050_ACCEL_CONFIG, 1, &data, 1, 100);
    if (status != HAL_OK) return HAL_ERROR;

    return HAL_OK;
}


HAL_StatusTypeDef MPU6050_ReadRawData(MPU6050_RawData_t *data)
{
    HAL_StatusTypeDef status;
    uint8_t buffer[14];


    status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, MPU6050_ACCEL_XOUT_H, 1, buffer, 14, 100);
    if (status != HAL_OK) {
        return status;
    }


    data->accel_x = (int16_t)((buffer[0] << 8) | buffer[1]);
    data->accel_y = (int16_t)((buffer[2] << 8) | buffer[3]);
    data->accel_z = (int16_t)((buffer[4] << 8) | buffer[5]);

    int16_t temp_raw = (int16_t)((buffer[6] << 8) | buffer[7]);
    data->temperature = (temp_raw / 340.0f) + 36.53f;

    data->gyro_x = (int16_t)((buffer[8] << 8) | buffer[9]);
    data->gyro_y = (int16_t)((buffer[10] << 8) | buffer[11]);
    data->gyro_z = (int16_t)((buffer[12] << 8) | buffer[13]);

    return HAL_OK;
}


void MPU6050_ProcessData(MPU6050_RawData_t *raw, IMU_Data_t *imu)
{
    float ay = (float)raw->accel_y / ACCEL_SENSITIVITY;
    float az = (float)raw->accel_z / ACCEL_SENSITIVITY;

    imu->accel_angle = atan2f(ay, az) * (180.0f / M_PI);

    imu->gyro_rate = (float)raw->gyro_x / GYRO_SENSITIVITY;
}


void ComplementaryFilter(IMU_Data_t *imu, float gyro_rate, float accel_angle, float dt)
{
    imu->filtered_angle = COMP_FILTER_ALPHA * (imu->filtered_angle + gyro_rate * dt)
                        + (1.0f - COMP_FILTER_ALPHA) * accel_angle;
}

void MPU6050_CalibrateGyro(float *offset_x, float *offset_y, float *offset_z, uint16_t samples)
{
    MPU6050_RawData_t raw;
    float sum_x = 0, sum_y = 0, sum_z = 0;

    for (uint16_t i = 0; i < samples; i++) {
        MPU6050_ReadRawData(&raw);
        sum_x += raw.gyro_x;
        sum_y += raw.gyro_y;
        sum_z += raw.gyro_z;
        HAL_Delay(5);
    }

    *offset_x = sum_x / samples;
    *offset_y = sum_y / samples;
    *offset_z = sum_z / samples;
}
