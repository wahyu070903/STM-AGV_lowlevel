/*
 * drivve.c
 *
 *  Created on: Nov 20, 2026
 *      Author: Orsted-793
 */

/*
 * drive.c
 *
 *  Created on: Nov 20, 2026
 *      Author: Orsted-793
 *
 *  - dt PID dan dt pengukuran kecepatan dihitung dari waktu sebenarnya
 *    (DWT->CYCCNT).
 *  - Mode relay feedback untuk autotune (drive_relay_*).
 *  - Setpoint dari serial (drive_set_tune_sp) yang mengalahkan CAN.
 *  - serial_tuning() lama (huart2) kini opsional: define DRIVE_SERIAL_DEBUG.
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

volatile float drive_kp  = DRIVE_PID_KP;
volatile float drive_ki  = DRIVE_PID_KI;
volatile float drive_kd  = DRIVE_PID_KD;

volatile float drive_sp  = 0.0f;
volatile float drive_pv  = 0.0f;
volatile float drive_out = 0.0f;

volatile uint8_t drive_relay_mode = 0;
volatile float   drive_relay_bias = 0.0f;
volatile float   drive_relay_d    = 0.0f;
volatile float   drive_relay_hyst = 0.0f;
static uint8_t   relay_prev = 0;
static uint8_t   relay_high = 1;
static float     relay_bias_eff = 0.0f;
static uint32_t  relay_edge_ms = 0;   /* waktu pergantian relay terakhir */
static uint32_t  relay_high_ms = 0;   /* lama fase tinggi terakhir */
static uint32_t  tune_start_ms = 0;
static uint32_t  relay_nudge_ms = 0;
#define DRIVE_RELAY_STUCK_MS 2000U


#ifndef DRIVE_D_FILTER_TAU_S
#define DRIVE_D_FILTER_TAU_S 0.05f
#endif

static uint8_t drive_tune_active = 0;
static float   drive_tune_sp = 0.0f;

static int32_t enc_count = 0;
static uint16_t last_raw = 0;
static int32_t last_count = 0;

static uint32_t last_time_cyc = 0;
static uint32_t ramp_time = 0;
static uint32_t state_time = 0;

static float speed_rpm = 0.0f;
static float speed_deriv = 0.0f;
static float target_rpm = 0.0f;

static float Input = 0.0f;
static float Output = 0.0f;
static int pwm_command = 0;

static uint8_t current_forward = 1;
static uint8_t stop_counter = 0;

static struct {
    float i_term;
    float d_filt;
    uint32_t last_cyc;
} pid;

typedef enum {
    DRIVE_RUN,
    DRIVE_RAMP_DOWN,
    DRIVE_WAIT_STOP,
    DRIVE_DIR_SETTLE
} drive_state_t;

static drive_state_t drive_state = DRIVE_RUN;

static void dwt_enable(void){
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline uint32_t cycles_now(void){
    return DWT->CYCCNT;
}

static inline float cycles_to_seconds(uint32_t cycles){
    return (float)cycles / (float)SystemCoreClock;
}

static inline uint32_t ms_to_cycles(uint32_t ms){
    return ms * (SystemCoreClock / 1000U);
}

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
    pid.i_term = 0.0f;
    pid.d_filt = 0.0f;
    pid.last_cyc = cycles_now();
}

static void pid_reset(void){
    pid.i_term = 0.0f;
    pid.d_filt = 0.0f;
    pid.last_cyc = cycles_now();
    Output = 0.0f;
}

void drive_pid_reset_integrator(void){
    if (drive_relay_mode) return;
    pid.i_term = clampf(Output - drive_kp * (Input - speed_rpm), 0.0f, DRIVE_MAX_PWM);
}

void drive_set_tune_sp(float rpm){
    drive_tune_sp = clampf(rpm, -DRIVE_MAX_RPM, DRIVE_MAX_RPM);
    drive_tune_active = 1;
    tune_start_ms = HAL_GetTick();
}

void drive_release_tune_sp(void){
    drive_tune_active = 0;
}

void drive_emergency_stop(void){
    drive_relay_mode = 0;
    drive_tune_active = 0;
    pwm_command = 0;
    pwm_write(&DRIVE_PWM_HTIM, DRIVE_PWM_CHANNEL, 0);
}

/* Batalkan relay tanpa bumpless transfer (motor keluar dari DRIVE_RUN). */
static void relay_abort(void){
    drive_relay_mode = 0;
    relay_prev = 0;
}

/* Bias otomatis: geser bias sampai fase tinggi dan rendah sama panjang. */
static void relay_adapt_bias(uint32_t high_ms, uint32_t low_ms){
    if (high_ms == 0U && low_ms == 0U) return;

    const float asym = ((float)high_ms - (float)low_ms) / (float)(high_ms + low_ms);
    const float lo = DRIVE_MIN_PWM + drive_relay_d;
    const float hi = DRIVE_MAX_PWM - drive_relay_d;

    relay_bias_eff = clampf(relay_bias_eff + 0.5f * drive_relay_d * asym, lo, hi);
}

static void pid_compute(void){

    /* ---------- Mode relay (autotune) ---------- */

    if (drive_relay_mode){
        if (!relay_prev){
            relay_prev = 1;

            relay_bias_eff = (drive_relay_bias > 0.0f) ? drive_relay_bias : Output;
            const float lo = DRIVE_MIN_PWM + drive_relay_d;
            const float hi = DRIVE_MAX_PWM - drive_relay_d;
            if (lo <= hi) relay_bias_eff = clampf(relay_bias_eff, lo, hi);

            relay_high = (speed_rpm < Input) ? 1 : 0;
            relay_edge_ms = HAL_GetTick();
            relay_high_ms = 0;
            relay_nudge_ms = relay_edge_ms;
            tune_start_ms = relay_edge_ms;
        }

        const uint8_t was_high = relay_high;

        if (relay_high){
            if (speed_rpm > Input + drive_relay_hyst) relay_high = 0;
        } else{
            if (speed_rpm < Input - drive_relay_hyst) relay_high = 1;
        }

        if (relay_high != was_high){
            const uint32_t t = HAL_GetTick();
            const uint32_t phase_ms = t - relay_edge_ms;
            relay_edge_ms = t;
            relay_nudge_ms = t;

            if (was_high){
                relay_high_ms = phase_ms;
            } else if (drive_relay_bias <= 0.0f && relay_high_ms > 0U){
                relay_adapt_bias(relay_high_ms, phase_ms);
            }
        }

        /* bias otomatis meleset jauh: relay tidak pernah berganti, geser bias */
        if (drive_relay_bias <= 0.0f &&
            (HAL_GetTick() - relay_nudge_ms) >= DRIVE_RELAY_STUCK_MS){
            relay_nudge_ms = HAL_GetTick();
            const uint32_t all_high = relay_high ? 1U : 0U;
            relay_adapt_bias(all_high ? 1U : 0U, all_high ? 0U : 1U);
        }

        Output = clampf(relay_bias_eff + (relay_high ? drive_relay_d : -drive_relay_d), DRIVE_MIN_PWM, DRIVE_MAX_PWM);
        drive_out = Output;
        return;
    }

    if (relay_prev){
        relay_prev = 0;
        /* bias relay = perkiraan PWM steady-state, jadi nilai awal integral */
        pid.i_term = clampf(relay_bias_eff, 0.0f, DRIVE_MAX_PWM);
        pid.d_filt = 0.0f;
        pid.last_cyc = cycles_now();
        return;
    }

    const uint32_t now_cyc = cycles_now();
    const uint32_t elapsed = now_cyc - pid.last_cyc;

    if (elapsed < ms_to_cycles(DRIVE_PID_SAMPLE_MS)) return;

    const float dt = cycles_to_seconds(elapsed);

    pid.last_cyc = now_cyc;

    const float error = Input - speed_rpm;

    pid.i_term = clampf(pid.i_term + drive_ki * error * dt, 0.0f, DRIVE_MAX_PWM);

    pid.d_filt += (speed_deriv - pid.d_filt) * (dt / (DRIVE_D_FILTER_TAU_S + dt));

    Output = clampf(drive_kp * error + pid.i_term - drive_kd * pid.d_filt, DRIVE_MIN_PWM, DRIVE_MAX_PWM);

    drive_out = Output;
}


static void sync_count(void){
    uint16_t raw = (uint16_t)__HAL_TIM_GET_COUNTER(&DRIVE_ENC_HTIM);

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
    dwt_enable();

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

    last_time_cyc = cycles_now();
    ramp_time = HAL_GetTick();
    state_time = HAL_GetTick();

    drive_state = DRIVE_RUN;

    pid_init();
}


float ema_filter(float input, float alpha){
    static float output = 0.0f;
    static uint8_t initialized = 0;

    if (!initialized){
        output = input;
        initialized = 1;
    }
    else{
        output = (alpha * input) + ((1.0f - alpha) * output);
    }

    return output;
}
void drive_measure_speed(void)
{
    if ((cycles_now() - last_time_cyc) < ms_to_cycles(SPEED_INTERVAL_MS))return;

    int32_t current = drive_get_count();

    const uint32_t now_cyc = cycles_now();
    const float dt = cycles_to_seconds(now_cyc - last_time_cyc);

    int32_t delta = current - last_count;

    float counts_per_wheel_rev = (float)PPR * ENCODER_MULTIPLIER * GEAR_RATIO;

    const float new_speed = ((float)delta * 60.0f) / (counts_per_wheel_rev * dt);

    // EMA Filter
    const float filtered_speed = ema_filter(new_speed, 0.1f);

    // Speed derivative
    speed_deriv = (absf(filtered_speed) - absf(speed_rpm)) / dt;

    speed_rpm = filtered_speed;

    last_count = current;
    last_time_cyc = now_cyc;
}

float drive_get_speed_rpm(void){
    return speed_rpm;
}

void drive_set_target_rpm(float rpm){
    if (drive_tune_active)
        return;

    target_rpm = clampf(
        rpm,
        -DRIVE_MAX_RPM,
        DRIVE_MAX_RPM
    );
}

void drive_serial_debug(void){
	char tx_buffer[128];
	int len = snprintf(tx_buffer, sizeof(tx_buffer), "%.2f,%.2f\n", Input, speed_rpm);
	HAL_UART_Transmit(&huart2, (uint8_t*)tx_buffer, len, 100);
}

void drive_update(void){
    uint32_t now = HAL_GetTick();

    if ((drive_tune_active || drive_relay_mode) &&
        (now - tune_start_ms) >= DRIVE_TUNE_TIMEOUT_MS){
        drive_relay_mode = 0;
        drive_tune_active = 0;
    }

    if (drive_tune_active)
        target_rpm = drive_tune_sp;

    drive_measure_speed();

    uint8_t requested_forward = (target_rpm >= 0.0f) ? 1 : 0;

    Input = absf(target_rpm);
    speed_rpm = absf(speed_rpm);

    drive_sp = Input;
    drive_pv = speed_rpm;

    switch (drive_state){
        /* ---------- NORMAL RUN ---------- */

        case DRIVE_RUN:

            if (target_rpm == 0.0f || requested_forward != current_forward){
                drive_state = DRIVE_RAMP_DOWN;

                ramp_time = now;

                relay_abort();

                pid_reset();

                break;
            }

            pid_compute();
            pwm_command = (int)Output;
            pwm_write(&DRIVE_PWM_HTIM, DRIVE_PWM_CHANNEL, (int)Output);

            break;

        /* ---------- RAMP DOWN ---------- */

        case DRIVE_RAMP_DOWN:

            if (now - ramp_time >= DRIVE_RAMP_INTERVAL_MS){
                ramp_time = now;

                int next_pwm = pwm_command - DRIVE_RAMP_DOWN_STEP;

                if (next_pwm < 0)
                    next_pwm = 0;
                pwm_command = next_pwm;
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

    /* telemetri: PWM yang benar-benar dikirim juga di luar DRIVE_RUN */
    if (drive_state != DRIVE_RUN)
        drive_out = (drive_state == DRIVE_RAMP_DOWN) ? (float)pwm_command : 0.0f;
}
