/*
 * steering.c
 *
 *  Created on: Nov 22, 2026
 *      Author: Orsted-793
 */

#include "steering.h"
#include "main.h"
#include "pwm.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#ifndef DEG_TO_RAD
#define DEG_TO_RAD 0.017453292519943295f
#endif

extern TIM_HandleTypeDef STEER_PWM_HTIM;
extern UART_HandleTypeDef huart2;


/* ------------------- PID (setara PID_v1, mode DIRECT) ------------------- */
static float Setpoint = 0.0f;
static float Input    = 0.0f;
static float Output   = 0.0f;

static struct {
    float    kp, ki, kd;
    float    i_term;
    float    last_input;
    uint32_t last_ms;
} pid;

static float clampf(float v, float lo, float hi){
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void pid_init(void){
    const float dt = STEER_PID_SAMPLE_MS / 1000.0f;
    pid.kp = STEER_PID_KP;
    pid.ki = STEER_PID_KI * dt;
    pid.kd = STEER_PID_KD / dt;
    pid.i_term     = 0.0f;
    pid.last_input = Input;
    pid.last_ms    = HAL_GetTick();
}

static void pid_compute(void){
    uint32_t now = HAL_GetTick();
    if (now - pid.last_ms < STEER_PID_SAMPLE_MS) return;
    pid.last_ms = now;

    float error = Setpoint - Input;
    float dIn   = Input - pid.last_input;

    pid.i_term = clampf(pid.i_term + pid.ki * error, -MAX_PWM, MAX_PWM);
    Output     = clampf(pid.kp * error + pid.i_term - pid.kd * dIn, -MAX_PWM, MAX_PWM);

    pid.last_input = Input;
}

/* ------------------------------- Encoder ------------------------------- */
uint16_t read_encoder(void){
	uint16_t data = 0;
	for(int channel = 0; channel < 12; channel++){
		HAL_GPIO_WritePin(S0_MULTIPLEXER_GPIO_Port, S0_MULTIPLEXER_Pin, (channel & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET);
		HAL_GPIO_WritePin(S1_MULTIPLEXER_GPIO_Port, S1_MULTIPLEXER_Pin, (channel & 0x02) ? GPIO_PIN_SET : GPIO_PIN_RESET);
		HAL_GPIO_WritePin(S2_MULTIPLEXER_GPIO_Port, S2_MULTIPLEXER_Pin, (channel & 0x04) ? GPIO_PIN_SET : GPIO_PIN_RESET);
		HAL_GPIO_WritePin(S3_MULTIPLEXER_GPIO_Port, S3_MULTIPLEXER_Pin, (channel & 0x08) ? GPIO_PIN_SET : GPIO_PIN_RESET);

		// NO OPERATION for settling time conditioning
		__NOP();
		__NOP();
		__NOP();

		GPIO_PinState state = HAL_GPIO_ReadPin(SIG_MULTIPLEXER_GPIO_Port, SIG_MULTIPLEXER_Pin);
		if(state == GPIO_PIN_RESET){
			 data |= (1U << channel);
		}
	}
	return data;
}

static int decode_bcd(uint16_t data){
    uint8_t ones      = (data >> 0)  & 0x0F;
    uint8_t tens      = (data >> 4)  & 0x0F;
    uint8_t hundreds  = (data >> 8)  & 0x0F;
    uint8_t thousands = (data >> 12) & 0x01;

    if (ones > 9 || tens > 9 || hundreds > 9 || thousands > 1) return -1;

    int value = ones + tens * 10 + hundreds * 100 + thousands * 1000;
    if (value > 1024) return -1;
    return value;
}

static float encoder_to_rad(void){
    int position = decode_bcd(read_encoder());
    if (position < 0) return NAN;

    float encoder_angle  = (float)position * 360.0f / 1024.0f;
    float steering_angle = encoder_angle - 180.0f;

    if (steering_angle >= 180.0f) steering_angle -= 360.0f;
    if (steering_angle < -180.0f) steering_angle += 360.0f;

    return (steering_angle - CORRECTION) * DEG_TO_RAD;
}

/* ------------------------------- Public API ------------------------------- */
void steer_reset_alarm(){
	HAL_GPIO_WritePin(STEER_ALMRST_GPIO_Port, STEER_ALMRST_Pin, GPIO_PIN_SET);
	HAL_Delay(100);
	HAL_GPIO_WritePin(STEER_ALMRST_GPIO_Port, STEER_ALMRST_Pin, GPIO_PIN_RESET);
}

void steering_init(void){
    HAL_GPIO_WritePin(STEER_START_GPIO_Port, STEER_START_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(STEER_RUN_GPIO_Port, STEER_RUN_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(STEER_DIR_GPIO_Port, STEER_DIR_Pin,  GPIO_PIN_SET);
    HAL_GPIO_WritePin(STEER_ALMRST_GPIO_Port, STEER_ALMRST_Pin,  GPIO_PIN_SET);

    HAL_TIM_PWM_Start(&STEER_PWM_HTIM, STEER_VRM_CH);
    pwm_write(&STEER_PWM_HTIM, STEER_VRM_CH, 0);
    steer_reset_alarm();
    pid_init();
}

float steering_read_angle(void)
{
    return encoder_to_rad();
}

void steering_change_dir(int dir){
	if(STEER_DIR_INVERT){
		HAL_GPIO_WritePin(STEER_DIR_GPIO_Port, STEER_DIR_Pin, dir ? GPIO_PIN_RESET : GPIO_PIN_SET);
	}else{
		HAL_GPIO_WritePin(STEER_DIR_GPIO_Port, STEER_DIR_Pin, dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
	}
}

void steering_set_degree(float rad){
    Setpoint = clampf(rad, -MAX_ANGULAR, MAX_ANGULAR);
}

void steer_serial_debug(void){
	char tx_buffer[128];
	int len = snprintf(tx_buffer, sizeof(tx_buffer), "%.2f,%.2f\n", Setpoint, Input);
	HAL_UART_Transmit(&huart2, (uint8_t*)tx_buffer, len, 100);
}

void steering_update(void){
    float angle = encoder_to_rad();
    if (isnan(angle)) {
        pwm_write(&STEER_PWM_HTIM, STEER_VRM_CH, 0);
        return;
    }

    Input = angle;
    pid_compute();

    if (fabsf(Output) < MIN_PWM) {
        pwm_write(&STEER_PWM_HTIM, STEER_VRM_CH, 0);
        return;
    }

    steering_change_dir(Output > 0);

    int pwm = (int)fabsf(Output);
    if (pwm > MAX_PWM) pwm = MAX_PWM;
    if (pwm > 0 && pwm < MIN_PWM) pwm = MIN_PWM;

    pwm_write(&STEER_PWM_HTIM, STEER_VRM_CH, pwm);
}


uint8_t watch_steer_status(void)
{
    static uint32_t high_start_time = 0;
    static uint8_t high_detected = 0;

    GPIO_PinState status = HAL_GPIO_ReadPin(
        STEER_ALM_GPIO_Port,
        STEER_ALM_Pin
    );

    if (status == GPIO_PIN_SET){
        if (high_detected == 0){
            high_start_time = HAL_GetTick();
            high_detected = 1;
        }

        if ((HAL_GetTick() - high_start_time) >= 500){
            // Error detected
            return 0;
        }
    }
    else
    {
        high_detected = 0;
        high_start_time = 0;
        return 1;
    }

    return 1;
}



