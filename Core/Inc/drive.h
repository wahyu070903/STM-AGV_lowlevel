/*
 * drive.h
 *
 *  Created on: Nov 20, 2026
 *      Author: Orsted-793
 */

#ifndef INC_DRIVE_H_
#define INC_DRIVE_H_


#include <stdint.h>

#define DRIVE_PWM_HTIM   htim5
#define DRIVE_RPWM_CH    TIM_CHANNEL_2
#define DRIVE_LPWM_CH    TIM_CHANNEL_3
#define DRIVE_ENC_HTIM   htim3
#define DRIVE_ENC_REVERSE 0


#define GEAR_RATIO 0.333f // 1/3 ratio
#define PPR 400
#define ENCODER_MULTIPLIER 4
#define SPEED_INTERVAL_MS 20

#define DRIVE_PID_KP 0.7643f
#define DRIVE_PID_KI 1.7158f
#define DRIVE_PID_KD 0.0851f
#define DRIVE_PID_SAMPLE_MS 40U
#define DRIVE_MAX_PWM 255
#define DRIVE_MIN_PWM 75
#define DRIVE_MAX_RPM 3000.0f

#define DRIVE_TUNE_TIMEOUT_MS 120000U

extern volatile float drive_kp, drive_ki, drive_kd;
extern volatile float drive_sp, drive_pv, drive_out;
extern volatile uint8_t drive_relay_mode;
extern volatile float drive_relay_bias, drive_relay_d, drive_relay_hyst;
void drive_pid_reset_integrator(void);
void drive_set_tune_sp(float rpm);
void drive_release_tune_sp(void);
void drive_emergency_stop(void);

void drive_init(void);
void drive_set_speed(int speed);
void drive_update(void);
void drive_set_target_rpm(float);
int32_t drive_get_count(void);
void drive_measure_speed(void);
float drive_get_speed_rpm(void);
void drive_serial_debug(void);
#endif /* INC_DRIVE_H_ */
