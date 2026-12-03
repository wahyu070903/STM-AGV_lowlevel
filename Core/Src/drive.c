/*
 * drivve.c
 *
 *  Created on: Nov 20, 2026
 *      Author: Orsted-793
 */


#include "drive.h"
#include "main.h"
#include "pwm.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>

extern TIM_HandleTypeDef DRIVE_PWM_HTIM;
extern TIM_HandleTypeDef DRIVE_ENC_HTIM;
extern UART_HandleTypeDef huart2;

#define DRIVE_DIR_FORWARD_STATE GPIO_PIN_SET
#define DRIVE_DIR_REVERSE_STATE GPIO_PIN_RESET

#define DRIVE_PWM_CHANNEL TIM_CHANNEL_2

#define DRIVE_RAMP_DOWN_STEP 8
#define DRIVE_RAMP_INTERVAL_MS 10
#define DRIVE_STOP_THRESHOLD_RPM 3.0f
#define DRIVE_STOP_CONFIRM_COUNT 5
#define DRIVE_DIR_SETTLE_MS 150

static int32_t enc_count = 0;
static uint16_t last_raw = 0;
static int32_t last_count = 0;

static uint32_t last_time = 0;
static uint32_t ramp_time = 0;
static uint32_t state_time = 0;

static float speed_rpm = 0.0f;
static float target_rpm = 0.0f;

static float Input = 0.0f;
static float Output = 0.0f;
static int pwm_command = 0;

static uint8_t current_forward = 1;
static uint8_t stop_counter = 0;

static struct {
    float kp, ki, kd;
    float i_term;
    float last_input;
    uint32_t last_ms;
} pid;

typedef enum {
    DRIVE_RUN,
    DRIVE_RAMP_DOWN,
    DRIVE_WAIT_STOP,
    DRIVE_DIR_SETTLE
} drive_state_t;

static drive_state_t drive_state = DRIVE_RUN;

static float clampf(float v, float lo, float hi){
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float absf(float v){
    return (v < 0.0f) ? -v : v;
}

static void drive_set_direction(uint8_t forward){
    if (forward) {
        HAL_GPIO_WritePin(
            DRIVE_DIR_GPIO_Port,
            DRIVE_DIR_Pin,
            DRIVE_DIR_FORWARD_STATE
        );
    } else {
        HAL_GPIO_WritePin(
            DRIVE_DIR_GPIO_Port,
            DRIVE_DIR_Pin,
            DRIVE_DIR_REVERSE_STATE
        );
    }

    current_forward = forward;
}

static void pid_init(void){
    float dt = DRIVE_PID_SAMPLE_MS / 1000.0f;

    pid.kp = DRIVE_PID_KP;
    pid.ki = DRIVE_PID_KI * dt;
    pid.kd = DRIVE_PID_KD / dt;

    pid.i_term = 0.0f;
    pid.last_input = 0.0f;
    pid.last_ms = HAL_GetTick();
}

static void pid_reset(void){
    pid.i_term = 0.0f;
    pid.last_input = Input;
    Output = 0.0f;
}

static void pid_compute(void){
    uint32_t now = HAL_GetTick();

    if (now - pid.last_ms < DRIVE_PID_SAMPLE_MS)
        return;

    pid.last_ms = now;

    float error = Input - speed_rpm;

    float dIn = Input - pid.last_input;

    pid.i_term = clampf(pid.i_term + pid.ki * error, 0.0f, DRIVE_MAX_PWM);

    Output = clampf(pid.kp * error + pid.i_term - pid.kd * dIn, DRIVE_MIN_PWM, DRIVE_MAX_PWM);
    pid.last_input = Input;
}


static void sync_count(void){
    uint16_t raw =
        (uint16_t)__HAL_TIM_GET_COUNTER(&DRIVE_ENC_HTIM);

    int16_t d = (int16_t)(raw - last_raw);

    last_raw = raw;

    if (DRIVE_ENC_REVERSE)
        enc_count -= d;
    else
        enc_count += d;
}

int32_t drive_get_count(void){
    sync_count();
    return enc_count;
}

void drive_init(void){
    HAL_GPIO_WritePin(
        DRIVE_START_GPIO_Port,
        DRIVE_START_Pin,
        GPIO_PIN_RESET
    );

    drive_set_direction(1);

    HAL_TIM_PWM_Start(
        &DRIVE_PWM_HTIM,
        DRIVE_PWM_CHANNEL
    );

    pwm_write(&DRIVE_PWM_HTIM, DRIVE_PWM_CHANNEL, 0);

    HAL_TIM_Encoder_Start(
        &DRIVE_ENC_HTIM,
        TIM_CHANNEL_ALL
    );

    last_raw = (uint16_t)
        __HAL_TIM_GET_COUNTER(&DRIVE_ENC_HTIM);

    enc_count = 0;
    last_count = 0;

    speed_rpm = 0.0f;
    target_rpm = 0.0f;

    last_time = HAL_GetTick();
    ramp_time = HAL_GetTick();
    state_time = HAL_GetTick();

    drive_state = DRIVE_RUN;

    pid_init();
}



void drive_measure_speed(void){
    uint32_t now = HAL_GetTick();

    if (now - last_time >= SPEED_INTERVAL_MS)
    {
        int32_t current = drive_get_count();

        int32_t delta = current - last_count;

        float dt = (now - last_time) / 1000.0f;

        float counts_per_wheel_rev =
            (float)PPR *
            ENCODER_MULTIPLIER *
            GEAR_RATIO;

        speed_rpm =
            ((float)delta * 60.0f) /
            (counts_per_wheel_rev * dt);

        last_count = current;
        last_time = now;
    }
}

float drive_get_speed_rpm(void){
    return speed_rpm;
}

void drive_set_target_rpm(float rpm){
    target_rpm = clampf(
        rpm,
        -DRIVE_MAX_RPM,
        DRIVE_MAX_RPM
    );
}

void serial_tuning(void){
	char tx_buffer[128];
	int len = snprintf(tx_buffer, sizeof(tx_buffer), "%.2f,%.2f\n", Input, speed_rpm);
	HAL_UART_Transmit(&huart2, (uint8_t*)tx_buffer, len, 100);
}

void drive_update(void){
    uint32_t now = HAL_GetTick();

    drive_measure_speed();

    uint8_t requested_forward = (target_rpm >= 0.0f) ? 1 : 0;

    Input = absf(target_rpm);
    speed_rpm = absf(speed_rpm);

    serial_tuning();
    switch (drive_state){
        /* ---------- NORMAL RUN ---------- */

        case DRIVE_RUN:

            if (target_rpm == 0.0f || requested_forward != current_forward){
                drive_state = DRIVE_RAMP_DOWN;

                ramp_time = now;

                pid_reset();

                break;
            }

            pid_compute();

            pwm_write(&DRIVE_PWM_HTIM, DRIVE_PWM_CHANNEL, (int)Output);

            break;

        /* ---------- RAMP DOWN ---------- */

        case DRIVE_RAMP_DOWN:

            if (now - ramp_time >= DRIVE_RAMP_INTERVAL_MS){
                ramp_time = now;

                int next_pwm =
                    pwm_command - DRIVE_RAMP_DOWN_STEP;

                if (next_pwm < 0)
                    next_pwm = 0;

                pwm_write(&DRIVE_PWM_HTIM, DRIVE_PWM_CHANNEL, next_pwm);
            }

            if (pwm_command == 0){
                drive_state = DRIVE_WAIT_STOP;
                stop_counter = 0;
            }

            break;

        /* ---------- WAIT UNTIL MOTOR STOPS ---------- */

        case DRIVE_WAIT_STOP:

            pwm_write(&DRIVE_PWM_HTIM, DRIVE_PWM_CHANNEL, 0);

            if (absf(speed_rpm) <= DRIVE_STOP_THRESHOLD_RPM){
                if (stop_counter < DRIVE_STOP_CONFIRM_COUNT)
                    stop_counter++;
            }
            else{
                stop_counter = 0;
            }

            if (stop_counter >= DRIVE_STOP_CONFIRM_COUNT){
                if (target_rpm != 0.0f){
                    requested_forward = (target_rpm > 0.0f) ? 1 : 0;

                    if (requested_forward != current_forward){
                        drive_set_direction(requested_forward);

                        state_time = now;

                        drive_state = DRIVE_DIR_SETTLE;
                    }
                    else{
                        pid_reset();
                        drive_state = DRIVE_RUN;
                    }
                }
                else{
                    pid_reset();
                    drive_state = DRIVE_RUN;
                }
            }

            break;

        /* ---------- DIRECTION SETTLE ---------- */

        case DRIVE_DIR_SETTLE:

        	pwm_write(&DRIVE_PWM_HTIM, DRIVE_PWM_CHANNEL, 0);

            if (now - state_time >= DRIVE_DIR_SETTLE_MS){
                pid_reset();
                drive_state = DRIVE_RUN;
            }

            break;
    }
}
