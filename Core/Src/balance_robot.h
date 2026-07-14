/*
 * balance_robot.h
 *
 *  Created on: Dec 6, 2025
 *      Author: Trong Tai
 */
#ifndef BALANCE_ROBOT_H
#define BALANCE_ROBOT_H

#include "stm32f4xx.h"
#include "stm32f4xx_hal.h"
#include <math.h>
#include <stdint.h>
#include <stdbool.h>

/* ==================== Hardware Defines ==================== */

// Motor Direction Pins
#define MOTOR_IN1_PIN       GPIO_PIN_4
#define MOTOR_IN2_PIN       GPIO_PIN_5
#define MOTOR_IN3_PIN       GPIO_PIN_6
#define MOTOR_IN4_PIN       GPIO_PIN_7
#define MOTOR_GPIO_PORT     GPIOA

// PWM Pins (TIM1)
#define MOTOR_ENA_PIN       GPIO_PIN_8  // TIM1_CH1
#define MOTOR_ENB_PIN       GPIO_PIN_9  // TIM1_CH2
#define MOTOR_PWM_PORT      GPIOA

// I2C Pins (MPU6050)
#define I2C_SCL_PIN         GPIO_PIN_6
#define I2C_SDA_PIN         GPIO_PIN_7
#define I2C_GPIO_PORT       GPIOB

// Encoder 1 Pins (TIM2)
#define ENC1_A_PIN          GPIO_PIN_15  // PA15 - TIM2_CH1
#define ENC1_B_PIN          GPIO_PIN_3   // PB3 - TIM2_CH2

// Encoder 2 Pins (TIM3)
#define ENC2_A_PIN          GPIO_PIN_6   // PC6 - TIM3_CH1
#define ENC2_B_PIN          GPIO_PIN_7   // PC7 - TIM3_CH2
#define ENC2_GPIO_PORT      GPIOC

/* ==================== MPU6050 Defines ==================== */

#define MPU6050_ADDR            0xD0  // 0x68 << 1
#define MPU6050_WHO_AM_I        0x75
#define MPU6050_PWR_MGMT_1      0x6B
#define MPU6050_SMPLRT_DIV      0x19
#define MPU6050_CONFIG          0x1A
#define MPU6050_GYRO_CONFIG     0x1B
#define MPU6050_ACCEL_CONFIG    0x1C
#define MPU6050_ACCEL_XOUT_H    0x3B
#define MPU6050_GYRO_XOUT_H     0x43

// Gyroscope sensitivity: 131 LSB/(°/s) for ±250°/s range
#define GYRO_SENSITIVITY        131.0f
// Accelerometer sensitivity: 16384 LSB/g for ±2g range
#define ACCEL_SENSITIVITY       16384.0f

/* ==================== Control Parameters ==================== */

// Sampling time (10ms = 100Hz)
#define DT                      0.01f
#define CONTROL_FREQ_HZ         100

// Complementary Filter coefficient (trust gyro more)
#define COMP_FILTER_ALPHA       0.98f

// PWM Configuration
#define PWM_MAX                 1000
#define PWM_PERIOD              1000  // TIM1 ARR value

// Encoder Configuration
#define ENCODER_PPR             280   // Pulses per revolution (adjust for your encoder)
#define WHEEL_CIRCUMFERENCE     0.2f  // Wheel circumference in meters (adjust)

// Angle PID (Outer Loop) - Kp1, Ki1, Kd1
#define KP_ANGLE                23.0f
#define KI_ANGLE               90.0f
#define KD_ANGLE               5.0f

// Speed PID (Inner Loop) - Kp2, Ki2
#define KP_SPEED                2.0f
#define KI_SPEED                0.05f

// Setpoint angle for balance (degrees)
#define SETPOINT_ANGLE          0.0f

// Safety limits
#define MAX_TILT_ANGLE          45.0f  // Stop motors if tilted beyond this
#define INTEGRAL_LIMIT          500.0f

// Position Hold Parameters
#define KP_POSITION             0.03f   // Rất nhỏ để điều chỉnh nhẹ nhàng
#define MAX_ANGLE_ADJUST        2.0f    // Giới hạn điều chỉnh góc

/* ==================== Data Structures ==================== */

/**
 * @brief MPU6050 raw data structure
 */
typedef struct {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
    float temperature;
} MPU6050_RawData_t;

/**
 * @brief Processed IMU data
 */
typedef struct {
    float accel_angle;      // Angle from accelerometer (degrees)
    float gyro_rate;        // Angular rate from gyroscope (degrees/s)
    float filtered_angle;   // Complementary filtered angle (degrees)
} IMU_Data_t;

/**
 * @brief PID Controller structure
 */
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float setpoint;
    float integral;
    float prev_error;
    float output;
    float integral_limit;
} PID_Controller_t;

/**
 * @brief Encoder data structure
 */
typedef struct {
    int32_t count;
    int32_t prev_count;
    float speed;            // Speed in encoder counts per second
    float velocity;         // Velocity in m/s (if needed)
} Encoder_Data_t;

/**
 * @brief Robot state structure
 */
typedef struct {
    IMU_Data_t imu;
    Encoder_Data_t encoder1;
    Encoder_Data_t encoder2;
    float target_speed;
    int16_t pwm_left;
    int16_t pwm_right;
    bool is_balanced;
    bool motors_enabled;
    // ===== THÊM =====
        float initial_position;      // Vị trí ban đầu
        float current_position;      // Vị trí hiện tại
        float position_error;        // Sai lệch vị trí
        float angle_adjustment;      // Điều chỉnh setpoint
} Robot_State_t;

/* ==================== Global Variables (extern) ==================== */

extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim1;   // PWM for motors
extern TIM_HandleTypeDef htim2;   // Encoder 1
extern TIM_HandleTypeDef htim3;   // Encoder 2
extern TIM_HandleTypeDef htim4;   // Control loop timer

extern Robot_State_t robot;
extern PID_Controller_t pid_angle;
extern PID_Controller_t pid_speed;

/* ==================== Function Prototypes ==================== */

// System Initialization
void SystemClock_Config(void);
void GPIO_Init(void);
void I2C1_Init(void);
void TIM1_PWM_Init(void);
void TIM2_Encoder_Init(void);
void TIM3_Encoder_Init(void);
void TIM4_ControlLoop_Init(void);

// MPU6050 Functions
HAL_StatusTypeDef MPU6050_Init(void);
HAL_StatusTypeDef MPU6050_ReadRawData(MPU6050_RawData_t *data);
void MPU6050_ProcessData(MPU6050_RawData_t *raw, IMU_Data_t *imu);
void ComplementaryFilter(IMU_Data_t *imu, float gyro_rate, float accel_angle, float dt);

// Encoder Functions
void Encoder_ReadAll(void);
float Encoder_GetAverageSpeed(void);

// PID Functions
void PID_Init(PID_Controller_t *pid, float kp, float ki, float kd, float setpoint);
float PID_Compute(PID_Controller_t *pid, float measurement, float dt);
void PID_Reset(PID_Controller_t *pid);

// Motor Functions
void Motor_SetPWM(int16_t pwm_left, int16_t pwm_right);
void Motor_Stop(void);
void Motor_Enable(void);
void Motor_Disable(void);

// Control Loop
void ControlLoop_Update(void);
void Balance_Init(void);

// Utility Functions
float Constrain(float value, float min, float max);
int16_t Constrain_Int(int16_t value, int16_t min, int16_t max);

#endif /* BALANCE_ROBOT_H */
