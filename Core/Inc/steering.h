/*
 * steering.h
 *
 *  Created on: Nov 20, 2026
 *      Author: Orsted-793
 */

#ifndef INC_STEERING_H_
#define INC_STEERING_H_

#include <stdint.h>

#define STEER_PWM_HTIM        htim1
#define STEER_VRM_CH          TIM_CHANNEL_1
#define STEER_ENC_ACTIVE_LOW  1

#define STEER_ENC_BITS        13
#define MAX_ANGULAR           0.785398f
#define MIN_PWM               40
#define MAX_PWM               255
#define CORRECTION            136.0f

#define STEER_PID_KP          1200.0f
#define STEER_PID_KI          0.0f
#define STEER_PID_KD          0.0f
#define STEER_PID_SAMPLE_MS   20

void  steering_init(void);
void  steering_update(void);
void  steering_set_degree(float rad);
float steering_read_angle(void);
void  steering_change_dir(int dir);
uint16_t read_encoder(void);

#endif /* INC_STEERING_H_ */
