/*
 * pid_motor.c
 *
 *  Created on: Dec 6, 2025
 *      Author: Trong Tai
 */


/**
 * @file pid_motor.c
 * @brief PID Controller and Motor Control for Self-Balancing Robot
 *
 * Implements:
 * - Cascade PID control (Angle PID -> Speed PID)
 * - Motor PWM control with direction logic
 * - Encoder reading and speed calculation
 */

#include "balance_robot.h"
#include<stdlib.h>


void PID_Init(PID_Controller_t *pid, float kp, float ki, float kd, float setpoint)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->setpoint = setpoint;
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output = 0.0f;
    pid->integral_limit = INTEGRAL_LIMIT;
}


float PID_Compute(PID_Controller_t *pid, float measurement, float dt)
{

    float error = pid->setpoint - measurement;


    float p_term = pid->Kp * error;


    pid->integral += pid->Ki * error * dt;
    pid->integral = Constrain(pid->integral, -pid->integral_limit, pid->integral_limit);
    float i_term = pid->integral;
    float d_term = -pid->Kd * robot.imu.gyro_rate;


    pid->prev_error = error;


    pid->output = p_term + i_term + d_term;

    return pid->output;
}


void PID_Reset(PID_Controller_t *pid)
{
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output = 0.0f;
}


void Encoder_ReadAll(void)
{
    int32_t enc1_count = (int32_t)(int16_t)__HAL_TIM_GET_COUNTER(&htim2);
    int32_t enc2_count = (int32_t)(int16_t)__HAL_TIM_GET_COUNTER(&htim3);

    robot.encoder1.speed = (float)(enc1_count - robot.encoder1.prev_count) / DT;
    robot.encoder2.speed = (float)(enc2_count - robot.encoder2.prev_count) / DT;

    robot.encoder1.count = enc1_count;
    robot.encoder2.count = enc2_count;
    robot.encoder1.prev_count = enc1_count;
    robot.encoder2.prev_count = enc2_count;

    robot.encoder1.velocity = (robot.encoder1.speed / ENCODER_PPR) * WHEEL_CIRCUMFERENCE;
    robot.encoder2.velocity = (robot.encoder2.speed / ENCODER_PPR) * WHEEL_CIRCUMFERENCE;
}

float Encoder_GetAverageSpeed(void)
{

    return (robot.encoder1.speed + robot.encoder2.speed) / 2.0f;
}



void Motor_SetPWM(int16_t pwm_left, int16_t pwm_right)
{
    pwm_left = Constrain_Int(pwm_left, -PWM_MAX, PWM_MAX);
    pwm_right = Constrain_Int(pwm_right, -PWM_MAX, PWM_MAX);

    robot.pwm_left = pwm_left;
    robot.pwm_right = pwm_right;

    if (pwm_left > 0) {
        HAL_GPIO_WritePin(MOTOR_GPIO_PORT, MOTOR_IN1_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_GPIO_PORT, MOTOR_IN2_PIN, GPIO_PIN_RESET);
    } else if (pwm_left < 0) {
        HAL_GPIO_WritePin(MOTOR_GPIO_PORT, MOTOR_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_GPIO_PORT, MOTOR_IN2_PIN, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(MOTOR_GPIO_PORT, MOTOR_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_GPIO_PORT, MOTOR_IN2_PIN, GPIO_PIN_RESET);
    }

    if (pwm_right > 0) {
        HAL_GPIO_WritePin(MOTOR_GPIO_PORT, MOTOR_IN3_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_GPIO_PORT, MOTOR_IN4_PIN, GPIO_PIN_RESET);
    } else if (pwm_right < 0) {
        HAL_GPIO_WritePin(MOTOR_GPIO_PORT, MOTOR_IN3_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_GPIO_PORT, MOTOR_IN4_PIN, GPIO_PIN_SET);
    } else {
        HAL_GPIO_WritePin(MOTOR_GPIO_PORT, MOTOR_IN3_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_GPIO_PORT, MOTOR_IN4_PIN, GPIO_PIN_RESET);
    }

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, abs(pwm_left));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, abs(pwm_right));
}


void Motor_Stop(void)
{
    HAL_GPIO_WritePin(MOTOR_GPIO_PORT, MOTOR_IN1_PIN | MOTOR_IN2_PIN |
                      MOTOR_IN3_PIN | MOTOR_IN4_PIN, GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);

    robot.pwm_left = 0;
    robot.pwm_right = 0;
    robot.motors_enabled = false;
}


void Motor_Enable(void)
{
    robot.motors_enabled = true;
}


void Motor_Disable(void)
{
    Motor_Stop();
    robot.motors_enabled = false;
}



float Constrain(float value, float min, float max)
{
    if (value < min) return min;
    if (value > max) return max;
    return value;
}

int16_t Constrain_Int(int16_t value, int16_t min, int16_t max)
{
    if (value < min) return min;
    if (value > max) return max;
    return value;
}
