/*
 * pid_tuner.h
 *
 *  Created on: Dec 3, 2026
 *      Author: Orsted-793
 */

#ifndef INC_PID_TUNER_H_
#define INC_PID_TUNER_H_

#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx_hal.h"

#define PID_TUNER_MAX_ENTRIES     4        /* jumlah PID yang bisa didaftarkan */
#define PID_TUNER_MAX_GAIN        10000.0f /* batas atas nilai Kp/Ki/Kd */
#define PID_TUNER_LOG_INTERVAL_MS 20       /* interval telemetri */

typedef struct
{
    const char     *name;      /* nama untuk perintah, mis. "drive" */
    volatile float *kp;
    volatile float *ki;
    volatile float *kd;
    volatile float *setpoint;  /* opsional (boleh NULL), dibaca untuk telemetri */
    volatile float *measured;  /* opsional, untuk telemetri */
    volatile float *output;    /* opsional, untuk telemetri */
    void (*on_change)(void);   /* opsional, dipanggil setelah gain berubah */

    /* Opsional: relay feedback autotune */
    volatile uint8_t *relay_mode;
    volatile float   *relay_bias;
    volatile float   *relay_d;
    volatile float   *relay_hyst;
    float             relay_d_max;   /* batas d yang diterima, 0 = tanpa batas */

    /* Opsional: setpoint lewat serial yang mengalahkan sumber lain (mis. CAN).
       Jika set_setpoint NULL, perintah sp menulis langsung ke *setpoint. */
    void (*set_setpoint)(float);
    void (*release_setpoint)(void);
} PidTuneEntry_t;

bool pid_tuner_init(UART_HandleTypeDef *huart);
bool pid_tuner_register(const PidTuneEntry_t *entry);

/* Panggil dari HAL_UART_RxCpltCallback dan HAL_UART_ErrorCallback */
void pid_tuner_rx_callback(UART_HandleTypeDef *huart);
void pid_tuner_error_callback(UART_HandleTypeDef *huart);

/* Panggil di loop utama */
void pid_tuner_process(void);
void pid_tuner_telemetry(uint32_t now_ms);

#endif /* INC_PID_TUNER_H_ */

